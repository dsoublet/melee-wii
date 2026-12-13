/* Native PowerPC runtime for the optional SlippWii USB drivers. */
#include <gccore.h>
#include <ogc/usb.h>
#include <string.h>
#include <unistd.h>
#include "so_platform.h"
#include "device.h"
#include "rtlk_drv.h"
#include "lwip/init.h"
#include "lwip/dhcp.h"
#include "lwip/dns.h"
#include "lwip/etharp.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

#define MAX_FRAME 1536
/* The adapter's threads run above every game thread (OSCreateThread maps the
 * game's 0..31 onto 80..49) and the DVD thread (100), below Slippi's network
 * thread (110). At 65/66 they were under the game's own threads, so a busy
 * game held received packets back, and the socket calls of Slippi's thread
 * waited on a lock the receive thread held while preempted. */
#define RX_PRIORITY    108
#define TIMER_PRIORITY 107
static RtlNetHandoff dev;
static const RtlkDriver *drv;
static SoMutex lock;
static struct netif netif;
static int link_up,have_ip;
static u32 started_ms;
static volatile int running,active;
static volatile int initializing,initialized;
static struct { u32 rx_frames,rx_dropped,rx_errors,tx_frames,tx_errors; s32 last_error; } st;
static u8 rx_buf[RTLK_RX_XFER_MAX] ATTRIBUTE_ALIGN(32);
static u8 tx_buf[MAX_FRAME+32] ATTRIBUTE_ALIGN(32);
static u8 ctrl[32] ATTRIBUTE_ALIGN(32);
static lwp_t receiver,timer;
extern int rtlk_sock_init(void);
void rtlk_lock(void) { so_mutex_lock(&lock); }
void rtlk_unlock(void) { so_mutex_unlock(&lock); }
int rtlk_link_up(void) { return link_up; }
int mu_lan_active(void) { return active; }
void rtlk_rx_error(void) { st.rx_errors++; }
u32_t sys_now(void) { return so_time_ms(); }
unsigned int rtlk_random(void) {
    static u32 seed;
    if (!seed) seed=(u32)so_timebase()|1;
    seed^=seed<<13;
    seed^=seed>>17;
    seed^=seed<<5;
    return seed;
}
s32 rtlk_ctrl(int in,u8 req,u16 val,u16 idx,u16 len,void *data) {
    if (len>sizeof(ctrl)) return -1;
    if (in) {
        memset(ctrl,0,sizeof(ctrl));
        s32 rc=USB_ReadCtrlMsg(dev.device_id,0xc0,req,val,idx,len,ctrl);
        if (rc>=0) memcpy(data,ctrl,len);
        return rc;
    }
    memcpy(ctrl,data,len);
    return USB_WriteCtrlMsg(dev.device_id,0x40,req,val,idx,len,ctrl);
}
#include "ethernet.inc"

static void *rx_loop(void *arg) {
    while (running) {
        s32 n=USB_ReadBlkMsg(dev.device_id,dev.ep_in,dev.rx_bufsz,rx_buf);
        if (n<0 || n>dev.rx_bufsz) {
            st.rx_errors++;
            st.last_error=n;
            usleep(20000);
            continue;
        }
        if (n==0) continue;	/* (a zero-length transfer: nothing to hand on) */
        rtlk_lock();
        if (running) drv->rx(rx_buf,n);
        rtlk_unlock();
    }
    return NULL;
}
static void *tick_loop(void *arg) {
    u32 last=so_time_ms()-500;
    while (running) {
        u32 now=so_time_ms();
        if (now-last>=500) {
            int speed=0,fdx=0;
            int up=drv->link(&speed,&fdx);
            last=now;
            rtlk_lock();
            /* As SlippWii's kernel: a USB error (up < 0) is not the link
             * going down, and a link that goes down keeps its address, so a
             * moment's error doesn't send DHCP back to the start and leave
             * the Wii without an address. */
            if (up>0 && !link_up) {
                link_up=1;
                netif_set_link_up(&netif);
                if (dhcp_start(&netif)!=ERR_OK) {
                    netif_set_link_down(&netif);
                    link_up=0;
                }
                so_log("USB LAN: %s link up, %d Mbps %s duplex, asking DHCP",drv->name,speed,fdx ? "full" : "half");
            } else if (up==0 && link_up) {
                link_up=0;
                netif_set_link_down(&netif);
                so_log("USB LAN: link down");
            }
            if (link_up && !have_ip && dhcp_supplied_address(&netif)) {
                u32 ip=ip4_addr_get_u32(netif_ip4_addr(&netif));
                have_ip=1;
                so_log("USB LAN: DHCP address after %u ms (x.x.%u.%u)",(unsigned)(now-started_ms),(unsigned)(ip>>8)&0xFF,(unsigned)ip&0xFF);
            }
            rtlk_unlock();
        }
        rtlk_lock();
        sys_check_timeouts();
        rtlk_unlock();
        usleep(5000);
    }
    return NULL;
}
u32 mu_lan_ip(void) {
    rtlk_lock();
    u32 ip=link_up && dhcp_supplied_address(&netif) ? ip4_addr_get_u32(netif_ip4_addr(&netif)) : 0;
    rtlk_unlock();
    return ip;
}
void mu_lan_mac(void *mac) { memcpy(mac,dev.mac,6); }

static int start_lan(void) {
    if (USB_Initialize()<0 || mu_detect(&dev)<0) return 0;
    switch (dev.driver) {
    case RTLNET_DRIVER_RTL815X: drv=&rtlk_drv_rtl815x; break;
    case RTLNET_DRIVER_RTL8156: drv=&rtlk_drv_rtl8156; break;
    case RTLNET_DRIVER_AX88179: drv=&rtlk_drv_ax88179; break;
    case RTLNET_DRIVER_AX88179A: drv=&rtlk_drv_ax88179a; break;
    default: goto fail;
    }
    if (!dev.ep_out_mps || !dev.ep_in || !dev.ep_out || so_mutex_init(&lock)<0) goto fail;
    if (!dev.rx_bufsz || dev.rx_bufsz>sizeof(rx_buf)) dev.rx_bufsz=sizeof(rx_buf);
    lwip_init();
    /* Until DHCP names the network's own, as SlippWii's kernel */
    {
        ip4_addr_t dns1,dns2;
        IP4_ADDR(&dns1,1,1,1,1);
        IP4_ADDR(&dns2,8,8,8,8);
        dns_setserver(0,&dns1);
        dns_setserver(1,&dns2);
    }
    if (!netif_add(&netif,IP4_ADDR_ANY4,IP4_ADDR_ANY4,IP4_ADDR_ANY4,NULL,netif_setup,ethernet_input)) goto fail;
    netif_set_default(&netif);
    netif_set_up(&netif);
    if (rtlk_sock_init()<0) goto fail;
    running=1;
    started_ms=so_time_ms();
    if (LWP_CreateThread(&timer,tick_loop,NULL,NULL,16384,TIMER_PRIORITY)<0) goto fail;
    if (LWP_CreateThread(&receiver,rx_loop,NULL,NULL,16384,RX_PRIORITY)<0) {
        running=0;
        LWP_JoinThread(timer,NULL);
        goto fail;
    }
    so_log("USB LAN: %s %04x:%04x set up, waiting for the link and DHCP",drv->name,dev.vid,dev.pid);
    /* Once an adapter is set up it stays the network, as on SlippWii: no
     * falling back to IOS because DHCP was slow (a link can take seconds to
     * come up, and the first DHCP requests go out before it has). net_init
     * says -1 until there's an address; its callers try again. */
    for (int i=0;i<150;i++) {
        if (mu_lan_ip()) break;
        usleep(100000);
    }
    if (!mu_lan_ip()) so_log("USB LAN: no DHCP address yet after 15 s; still trying");
    return 1;
fail:
    running=0;
    /* Never deinitialize USB globally. Storage can share the bus. */
    mu_close_adapter(dev.driver);
    return 0;
}

extern s32 __real_net_init(void);
s32 __wrap_net_init(void) {
    /* The launcher and online client can both request networking. Publish
     * the backend only once and never split concurrent callers across stacks. */
    for (;;) {
        u32 irq=IRQ_Disable();
        if (initialized) {
            IRQ_Restore(irq);
            break;
        }
        if (initializing) {
            IRQ_Restore(irq);
            usleep(10000);
            continue;
        }
        initializing=1;
        IRQ_Restore(irq);
        active=start_lan();
        so_log("USB LAN: %s",active ? drv->name : "using IOS networking");
        irq=IRQ_Disable();
        initialized=1;
        initializing=0;
        IRQ_Restore(irq);
        break;
    }
    if (active && !mu_lan_ip()) {
        /* A later call (the first waited at start_lan): a few seconds more */
        for (int i=0;i<50 && !mu_lan_ip();i++) usleep(100000);
    }
    return active ? (mu_lan_ip() ? 0 : -1) : __real_net_init();
}
