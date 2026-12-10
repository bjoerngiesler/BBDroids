#if !defined(DOSTORAGE_H)
#define DOSTORAGE_H

#include <stddef.h>
#include <string>

// D-O's persistent storage on the MKR WiFi 1010: BBRemotes' stored state (pairing, mixes, channel) and the
// parameter registry's groups, in the FlashStorage EEPROM emulation (EEPROM_EMULATION_SIZE, set in
// platformio.ini). Writes go to the RAM copy; step() commits them to flash once, shortly after the last write,
// so saving all parameter groups costs one flash write, not one per group. Uploading firmware erases the
// MKR's flash, and with it everything stored here.
//
// Layout: header (magic, size of BBRemotes' StorageBlock), the stored state with a valid flag, then the
// parameter groups as a list of entries (key, size, data). A header that doesn't match (first start, a
// BBRemotes update that changed the StorageBlock) starts with empty storage.
namespace dostorage {

void begin();
//! Commits pending writes to flash, STORAGE_COMMIT_DELAY_MS after the last one. Call from the droid's step().
void step();

// For Protocol::setStorageFunctions()
bool readRemoteState(void* data, size_t size);
bool writeRemoteState(const void* data, size_t size);

// For ParameterRegistry::setStorageFunctions()
int readParams(const std::string& key, void* data, size_t maxSize);
bool writeParams(const std::string& key, const void* data, size_t size);

}

#endif // DOSTORAGE_H
