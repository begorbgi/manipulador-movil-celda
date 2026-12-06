/* Tlaloc: lwIP NO_SYS Ethernet bridge to NXP Eth_43_GMAC 7.0.0.
 * Only called from main's polling loop, never from motor interrupts.
 */
#include "tlaloc_netif.h"
#include "Eth_43_GMAC.h"
#include "lwip/etharp.h"
#include "netif/ethernet.h"
#include "lwip/pbuf.h"
#include <string.h>

struct netif g_tlaloc_netif;
volatile unsigned g_tlaloc_rx_frames=0, g_tlaloc_tx_frames=0, g_tlaloc_tx_errors=0, g_tlaloc_rx_errors=0;
volatile unsigned long g_tlaloc_diag_arp=0, g_tlaloc_diag_ipv4=0;
volatile unsigned long g_tlaloc_diag_icmp=0, g_tlaloc_diag_tcp=0, g_tlaloc_diag_input_err=0;

/* TX diagnostic: counters and last outgoing Ethernet frame header. */
volatile unsigned g_tx_calls=0U, g_tx_provide_fail=0U, g_tx_copy_fail=0U;
volatile unsigned g_tx_transmit_fail=0U, g_tx_arp=0U, g_tx_ip=0U;
volatile unsigned g_tx_last_len=0U, g_tx_last_type=0U;
volatile unsigned g_tx_last_dst0=0U, g_tx_last_dst5=0U;
volatile unsigned g_tx_last_bufreq=0U, g_tx_last_transmit_ret=0U;

static err_t tlaloc_linkoutput(struct netif *n, struct pbuf *p)
{
    uint8 dst[6];
    uint8 hdr[14];
    uint8 *payload = NULL_PTR;
    uint16 length;
    Eth_BufIdxType buffer_index;
    Eth_FrameType ethertype;
    BufReq_ReturnType request;
    (void)n;
    ++g_tx_calls;
    if ((p == NULL) || (p->tot_len < 14U) || (p->tot_len > 1514U)) { ++g_tlaloc_tx_errors; return ERR_IF; }
    if (pbuf_copy_partial(p,hdr,14U,0U) != 14U) { ++g_tlaloc_tx_errors; return ERR_IF; }
    (void)memcpy(dst,hdr,6U);
    g_tx_last_len = (unsigned)p->tot_len;
    g_tx_last_dst0 = (unsigned)dst[0];
    g_tx_last_dst5 = (unsigned)dst[5];
    ethertype = (Eth_FrameType)((((uint16)hdr[12]) << 8U) | hdr[13]);
    g_tx_last_type = (unsigned)ethertype;
    if (ethertype == (Eth_FrameType)0x0806U) { ++g_tx_arp; }
    if (ethertype == (Eth_FrameType)0x0800U) { ++g_tx_ip; }
    length = (uint16)(p->tot_len - 14U);
    request = Eth_43_GMAC_ProvideTxBuffer(0U, 0U, &buffer_index, &payload, &length);
    g_tx_last_bufreq = (unsigned)request;
    if ((request != BUFREQ_OK) || (payload == NULL_PTR) || (length < (uint16)(p->tot_len-14U))) {
        ++g_tx_provide_fail; ++g_tlaloc_tx_errors; return ERR_MEM;
    }
    length = (uint16)(p->tot_len - 14U);
    if ((length != 0U) && (pbuf_copy_partial(p,payload,length,14U) != length)) {
        ++g_tx_copy_fail; ++g_tlaloc_tx_errors; return ERR_IF;
    }
    {
        Std_ReturnType result = Eth_43_GMAC_Transmit(0U,buffer_index,ethertype,(boolean)TRUE,length,dst);
        g_tx_last_transmit_ret = (unsigned)result;
        if (result != E_OK) { ++g_tx_transmit_fail; ++g_tlaloc_tx_errors; return ERR_IF; }
    }
    ++g_tlaloc_tx_frames;
    return ERR_OK;
}

err_t TlalocNetif_Init(struct netif *n)
{
    n->name[0] = 't'; n->name[1] = 'l';
    n->output = etharp_output;
    n->linkoutput = tlaloc_linkoutput;
    n->hwaddr_len = ETH_HWADDR_LEN;
    Eth_43_GMAC_GetPhysAddr(0U, n->hwaddr);
    n->mtu = 1500U;
    n->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET;
    return ERR_OK;
}

/* DataPtr is payload, NOT frame start. Driver strips 14-byte Ethernet header.
 * It is still part of one contiguous GMAC RX buffer; recover the 14 bytes.
 * Caller releases RX buffer after the synchronous lwIP input call.
 */
void TlalocNetif_Input(Eth_FrameType frame_type, const uint8 *payload, uint16 len)
{
    struct pbuf *b;
    uint16 size;
    (void)frame_type;
    if ((payload == NULL_PTR) || (len > 1500U)) { ++g_tlaloc_rx_errors; return; }
    size = (uint16)(len + 14U);
    /* Receive-only instrumentation before passing packet to lwIP. */
    if (len >= 20U) {
        const uint8 *eth = payload - 14U;
        uint16 ether_type = (uint16)(((uint16)eth[12U] << 8U) | (uint16)eth[13U]);
        if (ether_type == 0x0806U) { ++g_tlaloc_diag_arp; }
        else if (ether_type == 0x0800U) {
            uint8 ihl = (uint8)((payload[0U] & 0x0FU) * 4U);
            ++g_tlaloc_diag_ipv4;
            if ((ihl >= 20U) && (len >= ihl)) {
                if (payload[9U] == 1U) ++g_tlaloc_diag_icmp;
                else if (payload[9U] == 6U) ++g_tlaloc_diag_tcp;
            }
        }
    }
    b = pbuf_alloc(PBUF_RAW,size,PBUF_RAM);
    if (b == NULL) { ++g_tlaloc_rx_errors; return; }
    if (pbuf_take(b,payload-14U,size) != ERR_OK) { ++g_tlaloc_rx_errors; pbuf_free(b); return; }
    if (g_tlaloc_netif.input(b,&g_tlaloc_netif) != ERR_OK) { ++g_tlaloc_diag_input_err; ++g_tlaloc_rx_errors; pbuf_free(b); return; }
    ++g_tlaloc_rx_frames;
}

void TlalocNetif_Poll(void)
{
    Eth_RxStatusType status=ETH_NOT_RECEIVED;
    unsigned i;
    /* TX confirmation must be polled because TX IRQ is disabled. */
    Eth_43_GMAC_TxConfirmation(0U);
    /* Limit polling work per cycle; keep lwIP timeouts serviced. */
    for (i=0U;i<8U;i++) {
        Eth_43_GMAC_Receive(0U,0U,&status);
        if (status == ETH_NOT_RECEIVED) break;
    }
}
