#ifndef SLIMENRF_CONSOLE
#define SLIMENRF_CONSOLE

void console_usb_connected(void);
void console_usb_disconnected(void);

enum {
    EVT_CONSOLE_USB_CONNECTED = BIT(0)
};

#endif
