#if !defined(DOCRASH_H)
#define DOCRASH_H

// Crash report after a HardFault (see src/DOCrash.cpp)
namespace docrash {
  void begin();      // first thing in setup(): takes over what the fault handler left
  void report();     // prints it (or that there was none)
  bool happened();
  void memReport();  // heap end, stack pointer, free gap
};

#endif // DOCRASH_H
