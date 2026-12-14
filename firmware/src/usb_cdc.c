#include "usb_cdc.h"
#include "stm32f1xx.h"
#include "task.h"
#include <stdint.h>
#include <stddef.h>

/* --------------------------------------------------------------------------
 * USB Full-Speed Device minimal para STM32F103C8T6.
 * Clase: CDC ACM (Virtual COM sobre USB).
 * Importante: es USB real sobre PA11/PA12; no se usa ningun USART.
 * -------------------------------------------------------------------------- */

#define USB_MAX_PACKET          64u

#define EP0_TX_ADDR             0x0040u
#define EP0_RX_ADDR             0x0080u
#define EP1_TX_ADDR             0x00C0u
#define EP1_RX_ADDR             0x0100u
#define EP2_TX_ADDR             0x0140u


#define USB_EP_TYPE_BULK        0x0000u
#define USB_EP_TYPE_CONTROL     0x0200u
#define USB_EP_TYPE_ISO         0x0400u
#define USB_EP_TYPE_INTERRUPT   0x0600u

#define REQ_GET_STATUS          0x00u
#define REQ_CLEAR_FEATURE       0x01u
#define REQ_SET_FEATURE         0x03u
#define REQ_SET_ADDRESS         0x05u
#define REQ_GET_DESCRIPTOR      0x06u
#define REQ_GET_CONFIGURATION   0x08u
#define REQ_SET_CONFIGURATION   0x09u
#define REQ_GET_INTERFACE       0x0Au
#define REQ_SET_INTERFACE       0x0Bu

#define DESC_DEVICE             0x01u
#define DESC_CONFIGURATION      0x02u
#define DESC_STRING             0x03u

#define CDC_SET_LINE_CODING         0x20u
#define CDC_GET_LINE_CODING         0x21u
#define CDC_SET_CONTROL_LINE_STATE  0x22u
#define CDC_SEND_BREAK              0x23u

#define EP0_OUT_NONE            0u
#define EP0_OUT_LINE_CODING     1u

/* STM32F1 PMA: cada halfword logico ocupa una palabra de 32 bits fisica. */
static inline void pma_write16(uint16_t logical_offset, uint16_t value)
{
    *(volatile uint16_t *)(USB_PMAADDR + ((uint32_t)logical_offset * 2u)) = value;
}

static inline uint16_t pma_read16(uint16_t logical_offset)
{
    return *(volatile uint16_t *)(USB_PMAADDR + ((uint32_t)logical_offset * 2u));
}

static void pma_write(uint16_t logical_addr, const uint8_t *src, uint16_t len)
{
    uint16_t i;
    for (i = 0u; i < len; i += 2u) {
        uint16_t v = src[i];
        if ((uint16_t)(i + 1u) < len) {
            v |= (uint16_t)((uint16_t)src[i + 1u] << 8);
        }
        pma_write16((uint16_t)(logical_addr + i), v);
    }
}

static void pma_read(uint16_t logical_addr, uint8_t *dst, uint16_t len)
{
    uint16_t i;
    for (i = 0u; i < len; i += 2u) {
        uint16_t v = pma_read16((uint16_t)(logical_addr + i));
        dst[i] = (uint8_t)(v & 0xFFu);
        if ((uint16_t)(i + 1u) < len) {
            dst[i + 1u] = (uint8_t)(v >> 8);
        }
    }
}

static inline volatile uint16_t *ep_reg(uint8_t ep)
{
    return (volatile uint16_t *)((uintptr_t)&USB->EP0R + ((uintptr_t)ep * 4u));
}

static void ep_set_type_addr(uint8_t ep, uint16_t type)
{
    volatile uint16_t *r = ep_reg(ep);
    /* CTR=1 preserva los flags sin riesgo de limpiar uno concurrente; STAT/DTOG=0 no conmuta. */
    *r = (uint16_t)(USB_EP0R_CTR_RX | USB_EP0R_CTR_TX |
                    type | ((uint16_t)ep & USB_EP0R_EA));
}

static void ep_set_tx_stat(uint8_t ep, uint16_t desired)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t old = *r;
    uint16_t toggles = (uint16_t)((old & USB_EP0R_STAT_TX) ^ desired);
    *r = (uint16_t)(USB_EP0R_CTR_RX | USB_EP0R_CTR_TX |
                    (old & (USB_EP0R_EP_TYPE | USB_EP0R_EP_KIND | USB_EP0R_EA)) |
                    toggles);
}

static void ep_set_rx_stat(uint8_t ep, uint16_t desired)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t old = *r;
    uint16_t toggles = (uint16_t)((old & USB_EP0R_STAT_RX) ^ desired);
    *r = (uint16_t)(USB_EP0R_CTR_RX | USB_EP0R_CTR_TX |
                    (old & (USB_EP0R_EP_TYPE | USB_EP0R_EP_KIND | USB_EP0R_EA)) |
                    toggles);
}

static void ep_clear_ctr_rx(uint8_t ep)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t old = *r;
    *r = (uint16_t)(USB_EP0R_CTR_TX |
                    (old & (USB_EP0R_EP_TYPE | USB_EP0R_EP_KIND | USB_EP0R_EA)));
}

static void ep_clear_ctr_tx(uint8_t ep)
{
    volatile uint16_t *r = ep_reg(ep);
    uint16_t old = *r;
    *r = (uint16_t)(USB_EP0R_CTR_RX |
                    (old & (USB_EP0R_EP_TYPE | USB_EP0R_EP_KIND | USB_EP0R_EA)));
}

static inline uint16_t btable_off(uint8_t ep, uint8_t field)
{
    return (uint16_t)((uint16_t)ep * 8u + (uint16_t)field);
}

static void btable_set_tx_addr(uint8_t ep, uint16_t addr) { pma_write16(btable_off(ep, 0u), addr); }
static void btable_set_tx_count(uint8_t ep, uint16_t n)   { pma_write16(btable_off(ep, 2u), n); }
static void btable_set_rx_addr(uint8_t ep, uint16_t addr) { pma_write16(btable_off(ep, 4u), addr); }

static void btable_set_rx_size(uint8_t ep, uint16_t bytes)
{
    uint16_t v;
    if (bytes > 62u) {
        uint16_t blocks = (uint16_t)((bytes + 31u) / 32u);
        v = (uint16_t)(0x8000u | ((uint16_t)(blocks - 1u) << 10));
    } else {
        uint16_t blocks = (uint16_t)((bytes + 1u) / 2u);
        v = (uint16_t)(blocks << 10);
    }
    pma_write16(btable_off(ep, 6u), v);
}

static uint16_t btable_get_rx_count(uint8_t ep)
{
    return (uint16_t)(pma_read16(btable_off(ep, 6u)) & 0x03FFu);
}

/* Descriptores CDC ACM, un solo dispositivo. */
static const uint8_t device_desc[] = {
    18, DESC_DEVICE,
    0x00, 0x02,               /* USB 2.00 */
    0x02, 0x00, 0x00,         /* CDC device */
    64,                        /* EP0 max packet */
    (uint8_t)(TACHO_USB_VID & 0xFFu), (uint8_t)(TACHO_USB_VID >> 8),
    (uint8_t)(TACHO_USB_PID & 0xFFu), (uint8_t)(TACHO_USB_PID >> 8),
    0x00, 0x01,               /* device 1.00 */
    1, 2, 3,                   /* strings */
    1                          /* configurations */
};

static const uint8_t config_desc[] = {
    /* Configuration */
    9, DESC_CONFIGURATION,
    67, 0x00,                 /* wTotalLength */
    2, 1, 0,                  /* interfaces, value, string */
    0x80, 50,                 /* bus powered, 100 mA */

    /* Interface 0: CDC control */
    9, 0x04, 0, 0, 1,
    0x02, 0x02, 0x01, 0,

    /* CDC Header */
    5, 0x24, 0x00, 0x10, 0x01,
    /* Call management */
    5, 0x24, 0x01, 0x00, 0x01,
    /* ACM */
    4, 0x24, 0x02, 0x02,
    /* Union: master IF0, slave IF1 */
    5, 0x24, 0x06, 0x00, 0x01,

    /* EP2 IN interrupt */
    7, 0x05, 0x82, 0x03, 8, 0, 16,

    /* Interface 1: CDC data */
    9, 0x04, 1, 0, 2,
    0x0A, 0x00, 0x00, 0,

    /* EP1 OUT bulk */
    7, 0x05, 0x01, 0x02, 64, 0, 0,
    /* EP1 IN bulk */
    7, 0x05, 0x81, 0x02, 64, 0, 0
};

static const uint8_t string_lang[] = { 4, DESC_STRING, 0x09, 0x04 };
static const uint8_t string_mfr[] = {
    22, DESC_STRING,
    'U',0,'T',0,'N',0,'-',0,'F',0,'R',0,'C',0,' ',0,'T',0,'D',0
};
static const uint8_t string_product[] = {
    50, DESC_STRING,
    'B',0,'l',0,'u',0,'e',0,'P',0,'i',0,'l',0,'l',0,' ',0,
    'R',0,'T',0,'O',0,'S',0,' ',0,'T',0,'a',0,'c',0,'h',0,'o',0,'m',0,'e',0,'t',0,'e',0,'r',0
};
static const uint8_t string_serial[] = {
    18, DESC_STRING,
    'T',0,'A',0,'C',0,'H',0,'O',0,'0',0,'0',0,'1',0
};

static QueueHandle_t g_rx_queue = NULL;
static volatile uint8_t g_configured = 0u;
static volatile uint8_t g_ep1_tx_busy = 0u;

static const uint8_t *g_ctrl_ptr = NULL;
static uint16_t g_ctrl_remaining = 0u;
static uint8_t g_pending_address = 0u;
static uint8_t g_pending_address_valid = 0u;
static uint8_t g_ep0_out_pending = EP0_OUT_NONE;

/* 115200 8N1 como valor nominal. En USB CDC no determina la velocidad fisica. */
static uint8_t g_line_coding[7] = {
    0x00, 0xC2, 0x01, 0x00,   /* 115200 little endian */
    0x00,                     /* 1 stop */
    0x00,                     /* no parity */
    0x08                      /* 8 data bits */
};

static void ep0_send_packet(const uint8_t *data, uint16_t len)
{
    if ((data != NULL) && (len > 0u)) {
        pma_write(EP0_TX_ADDR, data, len);
    }
    btable_set_tx_count(0u, len);
    ep_set_tx_stat(0u, USB_EP_TX_VALID);
}

static void ep0_start_in(const uint8_t *data, uint16_t actual_len, uint16_t requested_len)
{
    uint16_t total = actual_len;
    uint16_t packet;

    if (total > requested_len) {
        total = requested_len;
    }

    g_ctrl_ptr = data;
    g_ctrl_remaining = total;

    packet = (g_ctrl_remaining > USB_MAX_PACKET) ? USB_MAX_PACKET : g_ctrl_remaining;
    ep0_send_packet(g_ctrl_ptr, packet);
    g_ctrl_ptr += packet;
    g_ctrl_remaining = (uint16_t)(g_ctrl_remaining - packet);
}

static void ep0_send_zlp(void)
{
    g_ctrl_ptr = NULL;
    g_ctrl_remaining = 0u;
    ep0_send_packet(NULL, 0u);
}

static void ep0_stall(void)
{
    ep_set_tx_stat(0u, USB_EP_TX_STALL);
    ep_set_rx_stat(0u, USB_EP_RX_STALL);
}

static void usb_configure_data_eps(uint8_t enabled)
{
    if (enabled != 0u) {
        ep_set_rx_stat(1u, USB_EP_RX_VALID);
        ep_set_tx_stat(1u, USB_EP_TX_NAK);
        ep_set_tx_stat(2u, USB_EP_TX_NAK);
    } else {
        ep_set_rx_stat(1u, USB_EP_RX_DIS);
        ep_set_tx_stat(1u, USB_EP_TX_DIS);
        ep_set_tx_stat(2u, USB_EP_TX_DIS);
    }
}

static void usb_bus_reset(void)
{
    g_configured = 0u;
    g_ep1_tx_busy = 0u;
    g_pending_address_valid = 0u;
    g_ep0_out_pending = EP0_OUT_NONE;
    g_ctrl_ptr = NULL;
    g_ctrl_remaining = 0u;

    USB->BTABLE = 0u;

    btable_set_tx_addr(0u, EP0_TX_ADDR);
    btable_set_tx_count(0u, 0u);
    btable_set_rx_addr(0u, EP0_RX_ADDR);
    btable_set_rx_size(0u, 64u);

    btable_set_tx_addr(1u, EP1_TX_ADDR);
    btable_set_tx_count(1u, 0u);
    btable_set_rx_addr(1u, EP1_RX_ADDR);
    btable_set_rx_size(1u, 64u);

    btable_set_tx_addr(2u, EP2_TX_ADDR);
    btable_set_tx_count(2u, 0u);

    ep_set_type_addr(0u, USB_EP_TYPE_CONTROL);
    ep_set_type_addr(1u, USB_EP_TYPE_BULK);
    ep_set_type_addr(2u, USB_EP_TYPE_INTERRUPT);

    ep_set_tx_stat(0u, USB_EP_TX_NAK);
    ep_set_rx_stat(0u, USB_EP_RX_VALID);
    usb_configure_data_eps(0u);

    USB->DADDR = USB_DADDR_EF; /* direccion 0 + enable */
}

typedef struct {
    uint8_t bmRequestType;
    uint8_t bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} usb_setup_t;

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void handle_get_descriptor(const usb_setup_t *s)
{
    uint8_t type = (uint8_t)(s->wValue >> 8);
    uint8_t index = (uint8_t)(s->wValue & 0xFFu);

    if (type == DESC_DEVICE) {
        ep0_start_in(device_desc, (uint16_t)sizeof(device_desc), s->wLength);
    } else if (type == DESC_CONFIGURATION) {
        ep0_start_in(config_desc, (uint16_t)sizeof(config_desc), s->wLength);
    } else if (type == DESC_STRING) {
        switch (index) {
            case 0u: ep0_start_in(string_lang, (uint16_t)sizeof(string_lang), s->wLength); break;
            case 1u: ep0_start_in(string_mfr, (uint16_t)sizeof(string_mfr), s->wLength); break;
            case 2u: ep0_start_in(string_product, (uint16_t)sizeof(string_product), s->wLength); break;
            case 3u: ep0_start_in(string_serial, (uint16_t)sizeof(string_serial), s->wLength); break;
            default: ep0_stall(); break;
        }
    } else {
        ep0_stall();
    }
}

static void handle_setup(const uint8_t *buf)
{
    usb_setup_t s;
    uint8_t req_type;
    static const uint8_t zero2[2] = {0u, 0u};
    static const uint8_t zero1[1] = {0u};

    s.bmRequestType = buf[0];
    s.bRequest = buf[1];
    s.wValue = rd16(&buf[2]);
    s.wIndex = rd16(&buf[4]);
    s.wLength = rd16(&buf[6]);
    req_type = (uint8_t)(s.bmRequestType & 0x60u);

    g_ep0_out_pending = EP0_OUT_NONE;
    ep_set_tx_stat(0u, USB_EP_TX_NAK);
    ep_set_rx_stat(0u, USB_EP_RX_VALID);

    if (req_type == 0x00u) {
        switch (s.bRequest) {
            case REQ_GET_DESCRIPTOR:
                handle_get_descriptor(&s);
                break;

            case REQ_SET_ADDRESS:
                g_pending_address = (uint8_t)(s.wValue & 0x7Fu);
                g_pending_address_valid = 1u;
                ep0_send_zlp();
                break;

            case REQ_SET_CONFIGURATION:
                g_configured = ((s.wValue & 0xFFu) == 1u) ? 1u : 0u;
                usb_configure_data_eps(g_configured);
                ep0_send_zlp();
                break;

            case REQ_GET_CONFIGURATION:
                {
                    static uint8_t cfg;
                    cfg = g_configured ? 1u : 0u;
                    ep0_start_in(&cfg, 1u, s.wLength);
                }
                break;

            case REQ_GET_STATUS:
                ep0_start_in(zero2, 2u, s.wLength);
                break;

            case REQ_GET_INTERFACE:
                ep0_start_in(zero1, 1u, s.wLength);
                break;

            case REQ_SET_INTERFACE:
            case REQ_CLEAR_FEATURE:
            case REQ_SET_FEATURE:
                ep0_send_zlp();
                break;

            default:
                ep0_stall();
                break;
        }
    } else if (req_type == 0x20u) {
        switch (s.bRequest) {
            case CDC_SET_LINE_CODING:
                if (s.wLength == 7u) {
                    g_ep0_out_pending = EP0_OUT_LINE_CODING;
                    ep_set_rx_stat(0u, USB_EP_RX_VALID);
                } else {
                    ep0_stall();
                }
                break;

            case CDC_GET_LINE_CODING:
                ep0_start_in(g_line_coding, 7u, s.wLength);
                break;

            case CDC_SET_CONTROL_LINE_STATE:
            case CDC_SEND_BREAK:
                ep0_send_zlp();
                break;

            default:
                ep0_stall();
                break;
        }
    } else {
        ep0_stall();
    }
}

static void handle_ep0_rx(void)
{
    uint16_t epr = *ep_reg(0u);
    uint16_t count = btable_get_rx_count(0u);
    uint8_t buf[64];
    uint8_t is_setup = ((epr & USB_EP0R_SETUP) != 0u) ? 1u : 0u;

    if (count > sizeof(buf)) {
        count = sizeof(buf);
    }
    if (count > 0u) {
        pma_read(EP0_RX_ADDR, buf, count);
    }
    ep_clear_ctr_rx(0u);

    if (is_setup != 0u) {
        if (count == 8u) {
            handle_setup(buf);
        } else {
            ep0_stall();
        }
    } else if (g_ep0_out_pending == EP0_OUT_LINE_CODING) {
        if (count == 7u) {
            uint8_t i;
            for (i = 0u; i < 7u; i++) {
                g_line_coding[i] = buf[i];
            }
            g_ep0_out_pending = EP0_OUT_NONE;
            ep0_send_zlp();
        } else {
            g_ep0_out_pending = EP0_OUT_NONE;
            ep0_stall();
        }
    } else {
        /* Status OUT de una transferencia de control IN. */
        ep_set_rx_stat(0u, USB_EP_RX_VALID);
    }
}

static void handle_ep0_tx(void)
{
    ep_clear_ctr_tx(0u);

    if (g_ctrl_remaining > 0u) {
        uint16_t packet = (g_ctrl_remaining > USB_MAX_PACKET) ? USB_MAX_PACKET : g_ctrl_remaining;
        ep0_send_packet(g_ctrl_ptr, packet);
        g_ctrl_ptr += packet;
        g_ctrl_remaining = (uint16_t)(g_ctrl_remaining - packet);
        return;
    }

    if (g_pending_address_valid != 0u) {
        USB->DADDR = (uint16_t)(USB_DADDR_EF | g_pending_address);
        g_pending_address_valid = 0u;
    }

    ep_set_tx_stat(0u, USB_EP_TX_NAK);
    ep_set_rx_stat(0u, USB_EP_RX_VALID);
}

static void handle_ep1_rx(BaseType_t *pxHigherPriorityTaskWoken)
{
    uint16_t count = btable_get_rx_count(1u);
    uint8_t buf[64];
    uint16_t i;

    if (count > sizeof(buf)) {
        count = sizeof(buf);
    }
    if (count > 0u) {
        pma_read(EP1_RX_ADDR, buf, count);
    }
    ep_clear_ctr_rx(1u);

    if (g_rx_queue != NULL) {
        for (i = 0u; i < count; i++) {
            char c = (char)buf[i];
            (void)xQueueSendFromISR(g_rx_queue, &c, pxHigherPriorityTaskWoken);
        }
    }

    ep_set_rx_stat(1u, USB_EP_RX_VALID);
}

static void handle_ep1_tx(void)
{
    ep_clear_ctr_tx(1u);
    g_ep1_tx_busy = 0u;
    ep_set_tx_stat(1u, USB_EP_TX_NAK);
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if ((USB->ISTR & USB_ISTR_RESET) != 0u) {
        USB->ISTR = (uint16_t)~USB_ISTR_RESET;
        usb_bus_reset();
    }

    while ((USB->ISTR & USB_ISTR_CTR) != 0u) {
        uint8_t ep = (uint8_t)(USB->ISTR & USB_ISTR_EP_ID);
        uint16_t epr = *ep_reg(ep);

        if (ep == 0u) {
            if ((epr & USB_EP0R_CTR_RX) != 0u) {
                handle_ep0_rx();
            }
            epr = *ep_reg(0u);
            if ((epr & USB_EP0R_CTR_TX) != 0u) {
                handle_ep0_tx();
            }
        } else if (ep == 1u) {
            if ((epr & USB_EP0R_CTR_RX) != 0u) {
                handle_ep1_rx(&xHigherPriorityTaskWoken);
            }
            epr = *ep_reg(1u);
            if ((epr & USB_EP0R_CTR_TX) != 0u) {
                handle_ep1_tx();
            }
        } else {
            if ((epr & USB_EP0R_CTR_RX) != 0u) {
                ep_clear_ctr_rx(ep);
            }
            epr = *ep_reg(ep);
            if ((epr & USB_EP0R_CTR_TX) != 0u) {
                ep_clear_ctr_tx(ep);
            }
        }
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void usb_cdc_init(QueueHandle_t rx_queue)
{
    volatile uint32_t delay;

    g_rx_queue = rx_queue;

    /* USB FS requiere 48 MHz exactos: PLL 72 MHz / 1.5. */
    RCC->CFGR &= ~RCC_CFGR_USBPRE;
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;

    /* Fuerza desconexion durante unos ms: PA12 (D+) a 0, luego se libera.
     * Esto permite que la PC reenumere al reiniciar la Blue Pill. */
    GPIOA->CRH &= ~(0xFu << 16);
    GPIOA->CRH |=  (0x2u << 16);       /* PA12 salida PP 2 MHz */
    GPIOA->BRR = (1u << 12);
    for (delay = 0u; delay < (SystemCoreClock / 200u); delay++) {
        __NOP();
    }
    GPIOA->CRH &= ~(0xFu << 16);
    GPIOA->CRH |=  (0x4u << 16);       /* PA12 entrada flotante */

    RCC->APB1ENR |= RCC_APB1ENR_USBEN;
    RCC->APB1RSTR |= RCC_APB1RSTR_USBRST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_USBRST;

    USB->CNTR = USB_CNTR_FRES;
    /* t_STARTUP >= 1 us segun RM0008 antes de limpiar FRES (margen ~20 us para clones). */
    for (delay = 0u; delay < (SystemCoreClock / 50000u); delay++) {
        __NOP();
    }
    USB->ISTR = 0u;
    USB->CNTR = 0u;

    usb_bus_reset();

    NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 6u);
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);

    USB->CNTR = USB_CNTR_CTRM | USB_CNTR_RESETM;
}

uint8_t usb_cdc_is_configured(void)
{
    return g_configured;
}

static uint8_t usb_send_packet(const uint8_t *data, uint16_t len)
{
    if ((g_configured == 0u) || (g_ep1_tx_busy != 0u) || (len > 64u)) {
        return 0u;
    }

    taskENTER_CRITICAL();
    if ((g_configured != 0u) && (g_ep1_tx_busy == 0u)) {
        g_ep1_tx_busy = 1u;
        pma_write(EP1_TX_ADDR, data, len);
        btable_set_tx_count(1u, len);
        ep_set_tx_stat(1u, USB_EP_TX_VALID);
        taskEXIT_CRITICAL();
        return 1u;
    }
    taskEXIT_CRITICAL();
    return 0u;
}

size_t usb_cdc_write(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    size_t sent = 0u;

    while ((sent < len) && (g_configured != 0u)) {
        uint16_t chunk = (uint16_t)((len - sent) > 64u ? 64u : (len - sent));
        uint32_t waited_ms = 0u;

        while ((g_ep1_tx_busy != 0u) && (g_configured != 0u)) {
            if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
                if (waited_ms >= 50u) {
                    /* Host no esta leyendo el endpoint IN: evita bloquear la tarea. */
                    return sent;
                }
                vTaskDelay(pdMS_TO_TICKS(1));
                waited_ms++;
            } else {
                break;
            }
        }
        if ((g_configured == 0u) || (g_ep1_tx_busy != 0u)) {
            break;
        }

        if (usb_send_packet(&p[sent], chunk) != 0u) {
            sent += chunk;
        }
    }

    return sent;
}

void usb_cdc_putc(char c)
{
    (void)usb_cdc_write(&c, 1u);
}

void usb_cdc_puts(const char *s)
{
    size_t n = 0u;
    while (s[n] != '\0') {
        n++;
    }
    (void)usb_cdc_write(s, n);
}
