/* Two CDC functions on SAM3X native USB. NOT yet run on hardware.
 * Uses the core's PluggableUSB endpoint allocation, without patching it.
 * Endpoint FIFO writes are polled and bounded: USB cannot stall the loop.
 */
#include <Arduino.h>
#include <string.h>
#include <USB/PluggableUSB.h>
#include <USB/USBCore.h>
#include <USB/USBDesc.h>
extern "C" {
#include "main.h"
#include "Protocol.h"
#include "Monitor.h"
}
extern volatile uint32_t _usbConfiguration;

// The core calls the first CDC descriptor hook before the pluggable hooks,
// including for OTHER_SPEED_CONFIGURATION. Remember which speed it asked for.
static bool otherSpeed;
static uint16_t PacketSize() { return Is_udd_full_speed_mode() ? 64 : 512; }
static int SendCdcDescriptor(uint8_t first, uint8_t ep, uint16_t packetSize) {
  const CDCDescriptor desc = {
    D_IAD(first, 2, CDC_COMMUNICATION_INTERFACE_CLASS, CDC_ABSTRACT_CONTROL_MODEL, 1),
    D_INTERFACE(first, 1, CDC_COMMUNICATION_INTERFACE_CLASS, CDC_ABSTRACT_CONTROL_MODEL, 1),
    D_CDCCS(CDC_HEADER, 0x10, 0x01),
    D_CDCCS(CDC_CALL_MANAGEMENT, 0x00, (uint8_t)(first + 1)),
    D_CDCCS4(CDC_ABSTRACT_CONTROL_MANAGEMENT, 0x02),
    D_CDCCS(CDC_UNION, first, (uint8_t)(first + 1)),
    D_ENDPOINT(USB_ENDPOINT_IN(ep), USB_ENDPOINT_TYPE_INTERRUPT, 16, 16),
    D_INTERFACE((uint8_t)(first + 1), 2, CDC_DATA_INTERFACE_CLASS, 0, 0),
    D_ENDPOINT(USB_ENDPOINT_OUT(ep + 1), USB_ENDPOINT_TYPE_BULK, packetSize, 0),
    D_ENDPOINT(USB_ENDPOINT_IN(ep + 2), USB_ENDPOINT_TYPE_BULK, packetSize, 0)
  };
  return USBD_SendControl(0, &desc, sizeof(desc));
}
// Strong replacements for the Arduino core's weak descriptor functions.
int CDC_GetInterface(uint8_t *count) {
  otherSpeed = false;
  *count += 2;
  return SendCdcDescriptor(0, 1, PacketSize());
}
int CDC_GetOtherInterface(uint8_t *count) {
  otherSpeed = true;
  *count += 2;
  return SendCdcDescriptor(0, 1, PacketSize() == 64 ? 512 : 64);
}

class MonitorCdc : public PluggableUSBModule {
  uint32_t types[3] = {EP_TYPE_INTERRUPT_IN, EP_TYPE_BULK_OUT, EP_TYPE_BULK_IN};
  uint8_t lineCoding[7] = {0x00, 0xc2, 0x01, 0, 0, 0, 8}; // 115200 8N1
public:
  volatile bool dtr = false;
  bool registered;
  MonitorCdc() : PluggableUSBModule(3, 2, types) {
    registered = PluggableUSB().plug(this); // before USBDevice.attach() in core main
  }
  uint8_t inEp() const { return pluggedEndpoint + 2; }
  uint8_t outEp() const { return pluggedEndpoint + 1; }
protected:
  int getInterface(uint8_t *count) override {
    *count += 2;
    uint16_t size = PacketSize();
    if (otherSpeed) size = size == 64 ? 512 : 64;
    return SendCdcDescriptor(pluggedInterface, pluggedEndpoint, size);
  }
  int getDescriptor(USBSetup&) override { return 0; }
  bool setup(USBSetup& s) override {
    if (s.wIndex != pluggedInterface) return false;
    if (s.bmRequestType == REQUEST_DEVICETOHOST_CLASS_INTERFACE && s.bRequest == CDC_GET_LINE_CODING) {
      if (s.wLength != sizeof(lineCoding)) return false;
      USBD_SendControl(0, lineCoding, sizeof(lineCoding));
      return true;
    }
    if (s.bmRequestType != REQUEST_HOSTTODEVICE_CLASS_INTERFACE) return false;
    if (s.bRequest == CDC_SET_LINE_CODING) {
      if (s.wLength != sizeof(lineCoding)) return false;
      USBD_RecvControl(lineCoding, sizeof(lineCoding));
      return true;
    }
    if (s.bRequest == CDC_SET_CONTROL_LINE_STATE) {
      dtr = s.wValueL & 1;
      return true; // never reset on a 1200-baud monitor-port close
    }
    return false;
  }
} static monitorCdc;

static bool CanSend(uint8_t ep) {
  return _usbConfiguration && (UOTGHS->UOTGHS_DEVEPTISR[ep] & UOTGHS_DEVEPTISR_TXINI);
}
// Unlike UDD_Send(), this never waits for TXINI. The caller checks CanSend;
// a concurrent bus reset may discard a packet but must not trap the superloop.
static void SendPacket(uint8_t ep, const void *data, unsigned len) {
  const uint8_t *src = (const uint8_t *)data;
  volatile uint8_t *fifo = (volatile uint8_t *)&udd_get_endpoint_fifo_access8(ep);
  for (unsigned i = 0; i < len; ++i) fifo[i] = src[i];
  UOTGHS->UOTGHS_DEVEPTICR[ep] = UOTGHS_DEVEPTICR_TXINIC;
  UOTGHS->UOTGHS_DEVEPTIDR[ep] = UOTGHS_DEVEPTIDR_FIFOCONC;
}
static uint8_t cliQueue[4096];
static unsigned cliHead, cliTail;
static bool cliZlp;
// Accept each complete monitor message atomically. MonitorPoll may prioritize
// a schema reply over a live frame on the next call; never retain its pointer.
static uint8_t monitorQueue[2048];
static unsigned monitorLen, monitorOffset;
static bool monitorZlp;
static void PollMonitorTx() {
  if (!_usbConfiguration || !monitorCdc.dtr) {
    monitorLen = monitorOffset = 0;
    monitorZlp = false;
    return;
  }
  uint8_t ep = monitorCdc.inEp();
  if (!CanSend(ep)) return;
  if (monitorZlp) {
    SendPacket(ep, monitorQueue, 0);
    monitorZlp = false;
    monitorLen = monitorOffset = 0;
  } else if (monitorLen) {
    unsigned n = min(monitorLen - monitorOffset, (unsigned)PacketSize());
    SendPacket(ep, monitorQueue + monitorOffset, n);
    monitorOffset += n;
    if (monitorOffset == monitorLen) {
      if (n == PacketSize()) monitorZlp = true;
      else monitorLen = monitorOffset = 0;
    }
  }
}
extern "C" void DueTransportInit(void) {
  if (!monitorCdc.registered) { Error_Handler(); }
  NVIC_SetPriority(UOTGHS_IRQn, 3); // control tick and PIO inputs can preempt USB
}
extern "C" uint8_t DueCliTransmit(uint8_t *data, uint16_t len) {
  if (!_usbConfiguration || !SerialUSB) return 0;
  for (unsigned i = 0; i < len; ++i) {
    unsigned next = (cliHead + 1) % sizeof(cliQueue);
    if (next == cliTail) return 1; // bounded queue; slow hosts can lose CLI output
    cliQueue[cliHead] = data[i];
    cliHead = next;
  }
  return 0;
}
extern "C" void DueTransportPoll(void) {
  PollMonitorTx();
  // Bound input work so a flooding host cannot starve Indicator/MonitorPoll.
  for (unsigned i = 0; i < 64 && SerialUSB.available(); ++i) {
    uint8_t b = SerialUSB.read();
    ProtocolRxFromIsrUsb(&b, 1);
  }
  if (!_usbConfiguration) {
    cliHead = cliTail = 0;
    cliZlp = false;
    monitorCdc.dtr = false;
    return;
  }
  uint8_t out = monitorCdc.outEp();
  if (Is_udd_out_received(out) || USBD_Available(out)) {
    // No OUT interrupt is enabled for the second function: drain in superloop.
    // A high-speed packet can take several polls; RXOUTI is acked only once.
    udd_ack_out_received(out);
    uint8_t bytes[64];
    unsigned n = USBD_Recv(out, bytes, sizeof(bytes));
    if (n && n <= sizeof(bytes)) MonitorRxFromIsrUsb(bytes, n);
    if (!n) UDD_ReleaseRX(out); // release an OUT zero-length packet as well
  }
  if (CanSend(CDC_TX)) {
    uint8_t bytes[512];
    unsigned n = 0;
    while (cliTail != cliHead && n < PacketSize()) {
      bytes[n++] = cliQueue[cliTail];
      cliTail = (cliTail + 1) % sizeof(cliQueue);
    }
    if (n || cliZlp) {
      SendPacket(CDC_TX, bytes, n);
      cliZlp = n == PacketSize();
    }
  }
}
extern "C" int DueMonitorTransmit(const uint8_t *data, uint16_t len) {
  if (!_usbConfiguration || !monitorCdc.dtr) return 1;
  if (len > sizeof(monitorQueue)) return 1; // current schema is bounded at 1536 B
  if (monitorLen) return 0;
  memcpy(monitorQueue, data, len);
  monitorOffset = 0;
  monitorLen = len;
  return 1;
}
