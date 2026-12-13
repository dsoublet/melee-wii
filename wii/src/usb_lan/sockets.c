/* Bridge only the libogc socket calls used by MU. Keep each session on
 * the same backend, including matchmaking, TLS, diagnostics and replays. */
#include <gccore.h>
#include <network.h>
#include <string.h>
#include "so_platform.h"
extern void rtlk_lock(void),rtlk_unlock(void),mu_lan_mac(void *);
extern int rtlk_link_up(void),mu_lan_active(void);
extern u32 mu_lan_ip(void);
#ifndef POLLIN
#define POLLIN 1
#define POLLOUT 8
#define POLLERR 32
#define POLLHUP 64
#define POLLNVAL 128
#endif
struct sendto_params { u32 has_destaddr; u8 destaddr[8]; };
/* Use lwIP's address helpers inside its socket engine. */
#undef IP4_ADDR
#undef ip4_addr1
#undef ip4_addr2
#undef ip4_addr3
#undef ip4_addr4
#include "sockets.inc"

#define WRAP(name,args,call) extern s32 __real_net_##name args; \
    s32 __wrap_net_##name args { if (!mu_lan_active()) return __real_net_##name call;
#define LOCKED(expr) rtlk_lock(); s32 result=(expr); rtlk_unlock(); return result; }
#define SLOT(expr) rtlk_lock(); Slot *slot=slot_of(fd); s32 result=slot ? (expr) : E_BADF; rtlk_unlock(); return result; }

WRAP(socket,(u32 domain,u32 type,u32 protocol),(domain,type,protocol))
    LOCKED(domain==AF_INET ? do_socket(type) : E_NOTSUP)
WRAP(close,(s32 fd),(fd))
    SLOT((slot_free(slot),0))
WRAP(bind,(s32 fd,struct sockaddr *addr,socklen_t len),(fd,addr,len))
    SLOT(addr && len>=8 ? do_bind(slot,(const u8*)addr) : E_INVAL)
WRAP(connect,(s32 fd,struct sockaddr *addr,socklen_t len),(fd,addr,len))
    SLOT(addr && len>=8 ? do_connect(slot,(const u8*)addr) : E_INVAL)
WRAP(listen,(s32 fd,u32 backlog),(fd,backlog))
    SLOT(do_listen(slot,backlog))
WRAP(accept,(s32 fd,struct sockaddr *addr,socklen_t *len),(fd,addr,len))
    SLOT(do_accept(slot,(u8*)addr,len ? *len : 0))
WRAP(poll,(struct pollsd *fds,s32 n,s32 timeout),(fds,n,timeout))
    LOCKED(n>=0 && (fds || !n) ? do_poll(fds,n,timeout) : E_INVAL)
WRAP(setsockopt,(s32 fd,u32 level,u32 opt,const void *value,socklen_t len),(fd,level,opt,value,len))
    rtlk_lock();
    Slot *s=slot_of(fd);
    /* Options it doesn't act on succeed, as in SlippWii's kernel */
    int r=s ? 0 : E_BADF;
    if (s && value && len>=sizeof(int)) {
        /* (not on a listening pcb: it has no flags field to write) */
        if (s->type==T_TCP && s->pcb.tcp && s->state!=S_LISTENING && level==IPPROTO_TCP && opt==TCP_NODELAY) {
            if (*(const int*)value) tcp_nagle_disable(s->pcb.tcp);
            else tcp_nagle_enable(s->pcb.tcp);
            r=0;
        } else if (s->type==T_UDP && level==SOL_SOCKET && opt==SO_BROADCAST) {
            if (*(const int*)value) ip_set_option(s->pcb.udp,SOF_BROADCAST);
            else ip_reset_option(s->pcb.udp,SOF_BROADCAST);
            r=0;
        }
    }
    rtlk_unlock();
    return r;
}
WRAP(sendto,(s32 fd,const void *buf,s32 len,u32 flags,struct sockaddr *to,socklen_t n),(fd,buf,len,flags,to,n))
    struct sendto_params sp={0};
    if (to) {
        if (n<8) return E_INVAL;
        sp.has_destaddr=1;
        memcpy(sp.destaddr,to,8);
    }
    SLOT(len>=0 && buf ? do_send(slot,buf,len,&sp) : E_INVAL)
WRAP(send,(s32 fd,const void *buf,s32 len,u32 flags),(fd,buf,len,flags))
    return __wrap_net_sendto(fd,buf,len,flags,NULL,0);
}
WRAP(recvfrom,(s32 fd,void *buf,s32 len,u32 flags,struct sockaddr *from,socklen_t *n),(fd,buf,len,flags,from,n))
    SLOT(len>=0 && buf ? do_recv(slot,buf,len,(u8*)from,n ? *n : 0) : E_INVAL)
WRAP(recv,(s32 fd,void *buf,s32 len,u32 flags),(fd,buf,len,flags))
    return __wrap_net_recvfrom(fd,buf,len,flags,NULL,NULL);
}
WRAP(get_mac_address,(void *mac),(mac))
    if (!mac) return E_INVAL;
    mu_lan_mac(mac);
    return 0;
}
extern u32 __real_net_gethostip(void);
u32 __wrap_net_gethostip(void) {
    return mu_lan_active() ? mu_lan_ip() : __real_net_gethostip();
}
extern struct hostent *__real_net_gethostbyname(const char *);
struct hostent *__wrap_net_gethostbyname(const char *name) {
    static u32 address;
    static char *aliases[]={NULL},*addresses[]={(char*)&address,NULL};
    static struct hostent entry;
    if (!mu_lan_active()) return __real_net_gethostbyname(name);
    if (!name || do_gethostbyname(name,strlen(name),(u8*)&address,4)<0) return NULL;
    entry.h_name=(char*)name;
    entry.h_aliases=aliases;
    entry.h_addrtype=AF_INET;
    entry.h_length=4;
    entry.h_addr_list=addresses;
    return &entry;
}
