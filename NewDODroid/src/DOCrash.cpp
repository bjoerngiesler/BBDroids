// Crash report. A HardFault used to stop the droid dead (the core's handler loops forever, USB included, so not
// even the bootloader's 1200 bps reset works). Now the handler notes where it happened in RAM that the startup
// code doesn't clear, resets the chip, and the next boot prints it on the console ("crash" prints it again).
// Turn the PC into a source line with:
//   ~/.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-addr2line -Cfpe .pio/build/mkrwifi1010/firmware.elf <pc> <lr>

#include <Arduino.h>
#include <LibBB.h>
#include "DOCrash.h"
#include <malloc.h>

extern "C" char* sbrk(int incr);

namespace {
struct CrashInfo {
  uint32_t magic;
  uint32_t r0, r1, r2, r3, r12, lr, pc, psr, sp;
  uint32_t count;
};
const uint32_t CRASH_MAGIC = 0xDEADD0D0;
}

// A fixed place in the middle of RAM: the bootloader, which runs after every reset, uses the bottom of RAM and the
// top of the stack, and the startup code clears only .bss. During setup() neither heap nor stack reach this far
// (the stack would need 8 KB). Overwritten during normal operation, but it is only read once, at boot.
#define crashInfo (*(volatile CrashInfo*)0x20006000)
static uint8_t resetCause = 0;
static CrashInfo lastCrash;
static bool haveLastCrash = false;

extern "C" void doHardFaultC(uint32_t* frame) {
  uint32_t count = crashInfo.magic == CRASH_MAGIC ? crashInfo.count : 0;
  crashInfo.r0 = frame[0]; crashInfo.r1 = frame[1]; crashInfo.r2 = frame[2]; crashInfo.r3 = frame[3];
  crashInfo.r12 = frame[4]; crashInfo.lr = frame[5]; crashInfo.pc = frame[6]; crashInfo.psr = frame[7];
  crashInfo.sp = uint32_t(frame);
  crashInfo.count = count + 1;
  crashInfo.magic = CRASH_MAGIC;
  NVIC_SystemReset();
}

// Cortex-M0+: find the stacked registers (MSP or PSP, by bit 2 of EXC_RETURN) and hand them to the C part
extern "C" __attribute__((naked)) void HardFault_Handler(void) {
  __asm volatile(
    "movs r0, #4      \n"
    "mov  r1, lr      \n"
    "tst  r0, r1      \n"
    "beq  1f          \n"
    "mrs  r0, psp     \n"
    "b    2f          \n"
    "1:               \n"
    "mrs  r0, msp     \n"
    "2:               \n"
    "ldr  r1, =doHardFaultC \n"
    "bx   r1          \n"
    ".ltorg           \n");
}

void docrash::begin() {
  resetCause = PM->RCAUSE.reg;
  if(crashInfo.magic == CRASH_MAGIC) {
    lastCrash.magic = crashInfo.magic;
    lastCrash.r0 = crashInfo.r0; lastCrash.r1 = crashInfo.r1; lastCrash.r2 = crashInfo.r2; lastCrash.r3 = crashInfo.r3;
    lastCrash.r12 = crashInfo.r12; lastCrash.lr = crashInfo.lr; lastCrash.pc = crashInfo.pc; lastCrash.psr = crashInfo.psr;
    lastCrash.sp = crashInfo.sp; lastCrash.count = crashInfo.count;
    haveLastCrash = true;
    crashInfo.magic = 0; // reported once per crash; a power cycle leaves random RAM, which won't have the magic
  }
}

static const char* resetCauseName(uint8_t c) {
  if(c & PM_RCAUSE_SYST) return haveLastCrash ? "HardFault (crash handler)" : "software reset";
  if(c & PM_RCAUSE_WDT) return "watchdog";
  if(c & PM_RCAUSE_EXT) return "reset pin";
  if(c & PM_RCAUSE_BOD33) return "brownout (3.3 V)";
  if(c & PM_RCAUSE_BOD12) return "brownout (1.2 V)";
  if(c & PM_RCAUSE_POR) return "power-on";
  return "unknown";
}

// Heap end (sbrk), stack pointer and the gap between them. The core's sbrk() doesn't check the stack: a heap that
// grows into it overwrites return addresses.
void docrash::memReport() {
  char top;
  char* heapEnd = sbrk(0);
  struct mallinfo mi = mallinfo();
  bb::printf("Memory: heap end 0x%08lx, stack 0x%08lx, gap %ld bytes; heap %d bytes in use, %d free inside the heap\n",
             (unsigned long)heapEnd, (unsigned long)&top, (long)(&top - heapEnd), mi.uordblks, mi.fordblks);
}

void docrash::report() {
  memReport();
  bb::printf("Last reset: %s (RCAUSE 0x%02x)\n", resetCauseName(resetCause), resetCause);
  if(!haveLastCrash) {
    bb::printf("No crash since power-up.\n");
    return;
  }
  bb::printf("CRASH: the last reset was a HardFault (%lu since power-up). pc=0x%08lx lr=0x%08lx sp=0x%08lx psr=0x%08lx\n",
             (unsigned long)lastCrash.count, (unsigned long)lastCrash.pc, (unsigned long)lastCrash.lr,
             (unsigned long)lastCrash.sp, (unsigned long)lastCrash.psr);
  bb::printf("       r0=0x%08lx r1=0x%08lx r2=0x%08lx r3=0x%08lx r12=0x%08lx\n", (unsigned long)lastCrash.r0,
             (unsigned long)lastCrash.r1, (unsigned long)lastCrash.r2, (unsigned long)lastCrash.r3,
             (unsigned long)lastCrash.r12);
}

bool docrash::happened() { return haveLastCrash; }
