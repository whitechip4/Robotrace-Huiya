#include "baud_test.h"

#include <assert.h>

#include "control.h"
static unsigned calls;
static bool Callback(Control&, const char* line) {
  ++calls;
  return DiagnosticBaud(line) != 0;
}
int main() {
  assert(DiagnosticBaud("BAUD 115200") == 115200);
  assert(DiagnosticBaud("BAUD 460800") == 460800);
  assert(DiagnosticBaud("BAUD 921600") == 921600);
  assert(DiagnosticBaud("BAUD 1500000") == 1500000);
  assert(DiagnosticBaud("BAUD 2000000") == 2000000);
  assert(DiagnosticBaud("BAUD 3000000") == 3000000);
  assert(DiagnosticBaud("BAUD 4000000") == 4000000);
  assert(DiagnosticBaud("BAUD 5000000") == 5000000);
  assert(!DiagnosticBaud("BAUD 0"));
  assert(!DiagnosticBaud("BAUD 4000000 junk"));
  assert(!DiagnosticBaud("BAUD -115200"));
  Recorder r;
  Control usb, tcp;
  usb.extension = Callback;
  const char* command = "BAUD 921600\n";
  for (const char* p = command; *p; ++p) usb.feed(*p, r, "boot");
  assert(calls == 1);
  for (const char* p = command; *p; ++p) tcp.feed(*p, r, "boot");
  assert(calls == 1 &&
         strstr(reinterpret_cast<char*>(tcp.output), "unsupported"));
  const uint8_t bad[] = {'B', 'A', 'U', 'D', ' ', 0,   '9',
                         '2', '1', '6', '0', '0', '\n'};
  for (uint8_t byte : bad) usb.feed(byte, r, "boot");
  assert(calls == 1 &&
         strstr(reinterpret_cast<char*>(usb.output), "invalid_character"));
}
