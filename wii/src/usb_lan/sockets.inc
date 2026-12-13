/* Adapted from dsoublet/SlippWii kernel/rtlnet/rtlk_sock.c. */
#include "lwip/tcp.h"
#include "lwip/udp.h"
#include "lwip/dns.h"
#include "lwip/pbuf.h"
#include "lwip/netif.h"

/* IOS's socket errors (so_tcp.c's, and the others we answer with) */
#define E_AGAIN         -6
#define E_ALREADY       -7
#define E_BADF          -8
#define E_CONNREFUSED   -13
#define E_INPROGRESS    -26
#define E_INVAL         -28
#define E_ISCONN        -30
#define E_MFILE         -36
#define E_NOMEM         -41
#define E_NOTCONN       -56
#define E_PIPE          -63
#define E_TIMEDOUT      -76
#define E_NOTSUP        -95
#define E_NETDOWN       -50
#ifdef RTLK_TRACE	/* host tests only */
#include <stdio.h>
#define TRACE(...) do { fprintf(stderr, __VA_ARGS__); } while (0)
#else
#define TRACE(...) do { } while (0)
#endif

#define SLOTS           16
#define UDP_QUEUE       32
#define ACCEPT_QUEUE    4
#define BLOCK_STEP_US   100000	/* a blocking request looks again this often */
#define CONNECT_MS      20000
#define DNS_MS          10000

enum { T_NONE, T_TCP, T_UDP };
enum { S_NEW, S_CONNECTING, S_CONNECTED, S_LISTENING, S_FAILED };

typedef struct {
	struct pbuf *p;
	u32 addr;
	u16 port;
} Datagram;

typedef struct {
	u8 type;		/* T_* (T_NONE: free) */
	u8 state;		/* S_*, TCP */
	u8 nonblock;
	u8 fin;			/* TCP: the peer closed */
	s32 error;		/* TCP: why it failed */
	u32 generation;		/* changes on close: a waiter checks it */
	union {
		struct tcp_pcb *tcp;
		struct udp_pcb *udp;
	} pcb;
	struct pbuf *rx;	/* TCP: received, not yet read */
	Datagram q[UDP_QUEUE];	/* UDP: received datagrams */
	u8 q_head, q_tail;
	s32 accepted[ACCEPT_QUEUE];	/* TCP listening: sockets made for new connections */
	u8 n_accepted;
	SoEvent event;
	u8 event_ready;
} Slot;

static Slot *slots;	/* on lwIP's heap: the code region has no room */
static SoMutex dns_lock;
static SoEvent dns_event;
static volatile int dns_done;
static ip_addr_t dns_result;
static u32 dns_seq;	/* the request dns_found's answer is for (one that timed out may answer later) */

static Slot *slot_of(s32 sock)
{
	if (sock < 1 || sock > SLOTS || !slots)
		return NULL;
	return slots[sock - 1].type != T_NONE ? &slots[sock - 1] : NULL;
}

static void wake(Slot *s)
{
	if (s && s->event_ready)
		so_event_signal(&s->event);
}

/* Waits for a callback to wake the slot, the lock released. Returns 0, or
 * E_BADF when the socket was closed meanwhile. */
static int wait_for(Slot *s, u32 timeout_us)
{
	u32 generation = s->generation;
	rtlk_unlock();
	so_event_wait(&s->event, timeout_us ? timeout_us : BLOCK_STEP_US);
	rtlk_lock();
	return s->generation == generation && s->type != T_NONE ? 0 : E_BADF;
}

static void read_sockaddr(const u8 *sa, ip_addr_t *addr, u16 *port)
{
    /* IOS uses eight bytes and does not promise natural alignment. */
    u32 address;
    memcpy(&address,sa+4,sizeof(address));
    ip_addr_set_ip4_u32(addr,address);
    *port=((u16)sa[2]<<8)|sa[3];
}

static void write_sockaddr(u8 *sa, u32 len, u32 addr, u16 port)
{
	struct sockaddr_in sin;
	if (!sa || len < 8)
		return;
	memset(&sin, 0, sizeof(sin));
	sin.sin_len = 8;
	sin.sin_family = AF_INET;
	sin.sin_port = lwip_htons(port);
	sin.sin_addr.s_addr = addr;
	memcpy(sa, &sin, 8);
}

/* ---- lwIP callbacks (lock held) --------------------------------------------- */

static void on_udp_received(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port)
{
	Slot *s = (Slot *)arg;
	u8 next = (u8)((s->q_head + 1) % UDP_QUEUE);
	(void)pcb;
	if (next == s->q_tail) {
		pbuf_free(p);
		return;
	}
	s->q[s->q_head].p = p;
	s->q[s->q_head].addr = ip4_addr_get_u32(ip_2_ip4(addr));
	s->q[s->q_head].port = port;
	s->q_head = next;
	wake(s);
}

static err_t on_tcp_received(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
	Slot *s = (Slot *)arg;
	(void)pcb;
	(void)err;
	if (!p)
		s->fin = 1;
	else if (s->rx)
		pbuf_cat(s->rx, p);
	else
		s->rx = p;
	wake(s);
	return ERR_OK;
}

static err_t on_tcp_sent(void *arg, struct tcp_pcb *pcb, u16_t len)
{
	(void)pcb;
	(void)len;
	wake((Slot *)arg);
	return ERR_OK;
}

static void on_tcp_failed(void *arg, err_t err)
{
	Slot *s = (Slot *)arg;
	if (!s)
		return;
	s->pcb.tcp = NULL;	/* lwIP has freed it */
	s->state = S_FAILED;
	s->error = err == ERR_RST ? E_CONNREFUSED : err == ERR_ABRT ? E_PIPE : E_NOTCONN;
	wake(s);
}

static err_t on_tcp_connected(void *arg, struct tcp_pcb *pcb, err_t err)
{
	Slot *s = (Slot *)arg;
	(void)pcb;
	s->state = err == ERR_OK ? S_CONNECTED : S_FAILED;
	if (err != ERR_OK)
		s->error = E_CONNREFUSED;
	wake(s);
	return ERR_OK;
}

static void tcp_attach(Slot *s, struct tcp_pcb *pcb)
{
	s->pcb.tcp = pcb;
	tcp_arg(pcb, s);
	tcp_recv(pcb, on_tcp_received);
	tcp_sent(pcb, on_tcp_sent);
	tcp_err(pcb, on_tcp_failed);
}

static s32 slot_new(u8 type);

/* A new connection gets its socket at once, so nothing it sends before the
 * kernel's accept() is lost. */
static err_t on_tcp_accepted(void *arg, struct tcp_pcb *pcb, err_t err)
{
	Slot *s = (Slot *)arg;
	s32 id;
	if (err != ERR_OK || !pcb)
		return ERR_VAL;
	if (s->n_accepted >= ACCEPT_QUEUE || (id = slot_new(T_TCP)) < 0)
		return ERR_MEM;	/* lwIP refuses the connection */
	tcp_attach(&slots[id - 1], pcb);
	slots[id - 1].state = S_CONNECTED;
	s->accepted[s->n_accepted++] = id;
	wake(s);
	return ERR_OK;
}

/* ---- slots -------------------------------------------------------------------- */

static s32 slot_new(u8 type)
{
	int i;
	for (i = 0; i < SLOTS; i++) {
		Slot *s = &slots[i];
		if (s->type != T_NONE)
			continue;
		s->type = type;
		s->state = S_NEW;
		s->nonblock = s->fin = 0;
		s->error = 0;
		s->rx = NULL;
		s->q_head = s->q_tail = 0;
		s->n_accepted = 0;
		s->pcb.tcp = NULL;
		if (!s->event_ready && so_event_init(&s->event) >= 0)
			s->event_ready = 1;
		return i + 1;
	}
	return E_MFILE;
}

static void slot_free(Slot *s)
{
	int i;
	if (s->type == T_UDP) {
		while (s->q_tail != s->q_head) {
			pbuf_free(s->q[s->q_tail].p);
			s->q_tail = (u8)((s->q_tail + 1) % UDP_QUEUE);
		}
		if (s->pcb.udp)
			udp_remove(s->pcb.udp);
	} else if (s->type == T_TCP) {
		if (s->rx)
			pbuf_free(s->rx);
		for (i = 0; i < s->n_accepted; i++)
			if (slot_of(s->accepted[i]))
				slot_free(slot_of(s->accepted[i]));
		s->n_accepted = 0;
		if (s->pcb.tcp && s->state == S_LISTENING) {
			/* A listening pcb is lwIP's smaller tcp_pcb_listen: it has no
			 * recv/sent/err fields to clear (with asserts off, tcp_recv()
			 * & co. would write past its end), and tcp_close() frees it. */
			tcp_arg(s->pcb.tcp, NULL);
			tcp_accept(s->pcb.tcp, NULL);
			tcp_close(s->pcb.tcp);
		} else if (s->pcb.tcp) {
			tcp_arg(s->pcb.tcp, NULL);
			tcp_recv(s->pcb.tcp, NULL);
			tcp_sent(s->pcb.tcp, NULL);
			tcp_err(s->pcb.tcp, NULL);
			if (tcp_close(s->pcb.tcp) != ERR_OK)
				tcp_abort(s->pcb.tcp);
		}
	}
	s->rx = NULL;
	s->pcb.tcp = NULL;
	s->type = T_NONE;
	s->generation++;
	wake(s);	/* a thread blocked on it sees the close */
}

/* ---- requests ----------------------------------------------------------------- */

static s32 do_socket(u32 type)
{
	s32 id;
	Slot *s;
	if (type != SOCK_STREAM && type != SOCK_DGRAM)
		return E_NOTSUP;
	id = slot_new(type == SOCK_STREAM ? T_TCP : T_UDP);
	if (id < 0)
		return id;
	s = &slots[id - 1];
	if (s->type == T_TCP) {
		struct tcp_pcb *pcb = tcp_new();
		if (!pcb) {
			s->type = T_NONE;
			return E_NOMEM;
		}
		tcp_attach(s, pcb);
	} else {
		s->pcb.udp = udp_new();
		if (!s->pcb.udp) {
			s->type = T_NONE;
			return E_NOMEM;
		}
		udp_recv(s->pcb.udp, on_udp_received, s);
	}
	return id;
}

static s32 do_bind(Slot *s, const u8 *name)
{
	ip_addr_t addr;
	u16 port;
	err_t e;
	read_sockaddr(name, &addr, &port);
	if (s->type == T_UDP)
		e = udp_bind(s->pcb.udp, &addr, port);
	else if (s->pcb.tcp)
		e = tcp_bind(s->pcb.tcp, &addr, port);
	else
		return E_INVAL;
	return e == ERR_OK ? 0 : E_INVAL;
}

static s32 do_connect(Slot *s, const u8 *name)
{
	ip_addr_t addr;
	u16 port;
	u32 start;
	read_sockaddr(name, &addr, &port);
	if (s->type == T_UDP)
		return udp_connect(s->pcb.udp, &addr, port) == ERR_OK ? 0 : E_INVAL;
	switch (s->state) {
	case S_CONNECTING:
		return E_ALREADY;
	case S_CONNECTED:
		return E_ISCONN;
	case S_FAILED:
		return s->error ? s->error : E_CONNREFUSED;
	case S_LISTENING:
		return E_INVAL;
	}
	if (!rtlk_link_up())
		return E_NETDOWN;
	if (tcp_connect(s->pcb.tcp, &addr, port, on_tcp_connected) != ERR_OK)
		return E_NOMEM;
	s->state = S_CONNECTING;
	if (s->nonblock)
		return E_INPROGRESS;
	for (start = so_time_ms(); s->state == S_CONNECTING; ) {
		if (wait_for(s, 0) < 0)
			return E_BADF;
		if (so_time_ms() - start >= CONNECT_MS)
			return E_TIMEDOUT;
	}
	return s->state == S_CONNECTED ? 0 : (s->error ? s->error : E_CONNREFUSED);
}

static s32 do_listen(Slot *s, u32 backlog)
{
	struct tcp_pcb *pcb;
	if (s->type != T_TCP || !s->pcb.tcp)
		return E_INVAL;
	pcb = tcp_listen_with_backlog(s->pcb.tcp, (u8_t)(backlog ? backlog : 1));
	if (!pcb)
		return E_NOMEM;
	s->pcb.tcp = pcb;	/* lwIP freed the old one */
	tcp_arg(pcb, s);
	tcp_accept(pcb, on_tcp_accepted);
	s->state = S_LISTENING;
	return 0;
}

static s32 do_accept(Slot *s, u8 *addr_out, u32 addr_len)
{
	Slot *n;
	s32 id;
	int i;
	if (s->state != S_LISTENING)
		return E_INVAL;
	while (!s->n_accepted) {
		if (s->nonblock)
			return E_AGAIN;
		if (wait_for(s, 0) < 0)
			return E_BADF;
	}
	id = s->accepted[0];
	for (i = 1; i < s->n_accepted; i++)
		s->accepted[i - 1] = s->accepted[i];
	s->n_accepted--;
	n = slot_of(id);
	if (!n)
		return E_BADF;
	if (n->pcb.tcp)
		write_sockaddr(addr_out, addr_len, ip4_addr_get_u32(ip_2_ip4(&n->pcb.tcp->remote_ip)), n->pcb.tcp->remote_port);
	return id;
}

static s32 do_send(Slot *s, const u8 *data, u32 len, const struct sendto_params *sp)
{
	if (s->type == T_UDP) {
		struct pbuf *p;
		err_t e;
		if (len > 0xFFFF - 28)
			return E_INVAL;
		p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)len, PBUF_RAM);
		if (!p)
			return E_NOMEM;
		pbuf_take(p, data, (u16_t)len);
		if (sp->has_destaddr) {
			ip_addr_t addr;
			u16 port;
			read_sockaddr(sp->destaddr, &addr, &port);
			e = udp_sendto(s->pcb.udp, p, &addr, port);
		} else {
			e = udp_send(s->pcb.udp, p);
		}
		pbuf_free(p);
		/* ERR_IF: the link is down; IOS (and SlippWii's kernel) count the
		 * datagram as sent and lose it, as a cable would, rather than fail
		 * the socket */
		return e == ERR_OK || e == ERR_IF ? (s32)len : e == ERR_MEM ? E_NOMEM : E_INVAL;
	}
	/* A blocking send queues all of it before returning, as IOS's does: the console mirroring
	 * (SlippiNetwork.c) sends a replay message of up to 25 KB in one sendto() and doesn't look
	 * at the count, and lwIP takes TCP_SND_BUF (11680 bytes) at a time. A non-blocking one
	 * returns what fitted (so_tcp.c sends the rest). */
	u32 sent = 0;
	for (;;) {
		u32 room;
		if (s->state != S_CONNECTED || !s->pcb.tcp) {
			if (sent)
				return (s32)sent;
			return s->state == S_FAILED ? (s->error ? s->error : E_PIPE) : E_NOTCONN;
		}
		room = tcp_sndbuf(s->pcb.tcp);
		if (tcp_sndqueuelen(s->pcb.tcp) >= TCP_SND_QUEUELEN - 2)
			room = 0;
		if (room) {
			u32 n = len - sent < room ? len - sent : room;
			if (tcp_write(s->pcb.tcp, data + sent, (u16_t)n, TCP_WRITE_FLAG_COPY) == ERR_OK) {
				tcp_output(s->pcb.tcp);
				sent += n;
				if (sent == len || s->nonblock)
					return (s32)sent;
				continue;
			}
		}
		if (s->nonblock)
			return sent ? (s32)sent : E_AGAIN;
		if (wait_for(s, 0) < 0)
			return sent ? (s32)sent : E_BADF;
	}
}

static s32 do_recv(Slot *s, u8 *buf, u32 len, u8 *from, u32 from_len)
{
	if (s->type == T_UDP) {
		Datagram *d;
		u32 n;
		while (s->q_tail == s->q_head) {
			if (s->nonblock)
				return E_AGAIN;
			if (wait_for(s, 0) < 0)
				return E_BADF;
		}
		d = &s->q[s->q_tail];
		n = d->p->tot_len < len ? d->p->tot_len : len;
		pbuf_copy_partial(d->p, buf, (u16_t)n, 0);
		write_sockaddr(from, from_len, d->addr, d->port);
		pbuf_free(d->p);
		s->q_tail = (u8)((s->q_tail + 1) % UDP_QUEUE);
		return (s32)n;
	}
	for (;;) {
		if (s->rx) {
			u32 n = s->rx->tot_len < len ? s->rx->tot_len : len;
			pbuf_copy_partial(s->rx, buf, (u16_t)n, 0);
			s->rx = pbuf_free_header(s->rx, (u16_t)n);
			if (s->pcb.tcp)
				tcp_recved(s->pcb.tcp, (u16_t)n);
			if (from && s->pcb.tcp)
				write_sockaddr(from, from_len, ip4_addr_get_u32(ip_2_ip4(&s->pcb.tcp->remote_ip)), s->pcb.tcp->remote_port);
			return (s32)n;
		}
		if (s->fin)
			return 0;
		if (s->state == S_FAILED)
			return s->error ? s->error : E_NOTCONN;
		if (s->state != S_CONNECTED)
			return E_NOTCONN;
		if (s->nonblock)
			return E_AGAIN;
		if (wait_for(s, 0) < 0)
			return E_BADF;
	}
}

static u32 poll_events(s32 sock, u32 events)
{
	Slot *s = slot_of(sock);
	u32 r = 0;
	if (!s)
		return POLLNVAL;
	if (s->type == T_UDP) {
		if (s->q_tail != s->q_head)
			r |= POLLIN;
		r |= POLLOUT;
	} else {
		if (s->rx || s->fin || s->n_accepted)
			r |= POLLIN;
		if (s->fin)
			r |= POLLHUP;
		if (s->state == S_FAILED)
			r |= POLLERR | POLLHUP;
		if (s->state == S_CONNECTED && s->pcb.tcp && tcp_sndbuf(s->pcb.tcp))
			r |= POLLOUT;
	}
	return r & (events | POLLERR | POLLHUP | POLLNVAL);
}

static s32 do_poll(struct pollsd *sds, u32 n, s32 timeout_ms)
{
	u32 start = so_time_ms(), i;
	for (;;) {
		s32 ready = 0;
		for (i = 0; i < n; i++) {
			sds[i].revents = poll_events(sds[i].socket, sds[i].events);
			if (sds[i].revents)
				ready++;
		}
		if (ready || timeout_ms == 0 || (timeout_ms > 0 && so_time_ms() - start >= (u32)timeout_ms))
			return ready;
		rtlk_unlock();
		so_sleep_us(2000);
		rtlk_lock();
	}
}

/* ---- DNS: IOS's hostent, in the layout so_socket.c's resolve() reads ------- */

static void dns_found(const char *name, const ip_addr_t *addr, void *arg)
{
	(void)name;
	if ((u32)(unsigned long)arg != dns_seq)
		return;	/* an earlier request's, which has given up */
	if (addr)
		dns_result = *addr;
	else
		ip_addr_set_zero(&dns_result);
	dns_done = 1;
	so_event_signal(&dns_event);
}

static s32 do_gethostbyname(const char *name, u32 name_len, u8 *out, u32 out_len)
{
	char host[256];
	u32 start, ip;
	err_t e;
	if (out_len < 4 || !name_len || name_len > 255)
		return E_INVAL;
	if (name_len > sizeof(host) - 1)
		name_len = sizeof(host) - 1;
	memcpy(host, name, name_len);
	host[name_len] = 0;
	so_mutex_lock(&dns_lock);
	rtlk_lock();
	dns_done = 0;
	ip_addr_set_zero(&dns_result);
	e = dns_gethostbyname(host, &dns_result, dns_found, (void *)(unsigned long)++dns_seq);
	rtlk_unlock();
	if (e == ERR_INPROGRESS) {
		for (start = so_time_ms(); !dns_done && so_time_ms() - start < DNS_MS; )
			so_event_wait(&dns_event, BLOCK_STEP_US);
		e = dns_done ? ERR_OK : ERR_TIMEOUT;
	}
	rtlk_lock();
	ip = ip4_addr_get_u32(ip_2_ip4(&dns_result));
	dns_seq++;	/* (a late answer to this request is ignored) */
	rtlk_unlock();
	so_mutex_unlock(&dns_lock);
	if (e != ERR_OK || !ip)
		return -1;
	memcpy(out, &ip, 4);
    return 0;
}

int rtlk_sock_init(void)
{
	/* 32-byte aligned: each slot's event holds an IOS message queue */
	u8 *mem = (u8 *)mem_calloc(1, SLOTS * sizeof(Slot) + 32);
	slots = mem ? (Slot *)(((uintptr_t)mem + 31) & ~(uintptr_t)31) : NULL;
	if (!slots || so_mutex_init(&dns_lock) < 0 || so_event_init(&dns_event) < 0)
		return -1;
	return 0;
}

