#ifndef USB_CDC_H
#define USB_CDC_H

#include <stdint.h>
#include <stddef.h>
#include "FreeRTOS.h"
#include "queue.h"

/* USB CDC ACM directo por el conector micro-USB de Blue Pill.
 * Fisicamente usa PA11 = USB D- y PA12 = USB D+.
 * NO utiliza USART1/UART ni PA9/PA10.
 */

#define TACHO_USB_VID  0xCAFEu
#define TACHO_USB_PID  0x4001u

void usb_cdc_init(QueueHandle_t rx_queue);
uint8_t usb_cdc_is_configured(void);
size_t usb_cdc_write(const void *data, size_t len);
void usb_cdc_putc(char c);
void usb_cdc_puts(const char *s);

#endif
