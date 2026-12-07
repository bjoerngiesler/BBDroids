#include <Arduino.h>
#include <FlashAsEEPROM.h>
#include <LibBBRemotes.h>
#include <vector>

#include "DOStorage.h"

static const uint16_t MAGIC = 0xD0D1;
static const uint8_t STATE_VALID = 0xBA;
static const unsigned long STORAGE_COMMIT_DELAY_MS = 200;

static const size_t KEY_LEN = 16;                           // ParameterRegistry::storageKey(): at most 15 chars
static const size_t STATE_FLAG_ADDR = 4;                     // after magic (2) and StorageBlock size (2)
static const size_t STATE_ADDR = STATE_FLAG_ADDR + 1;
static const size_t STATE_SIZE = sizeof(bb::rmt::StorageBlock);
static const size_t PARAMS_ADDR = STATE_ADDR + STATE_SIZE;   // entries: key[KEY_LEN], uint16 size, data
static const size_t ENTRY_HEADER = KEY_LEN + 2;

static_assert(PARAMS_ADDR + 256 <= EEPROM_EMULATION_SIZE, "EEPROM_EMULATION_SIZE too small for the stored state");

static bool dirty_ = false;
static unsigned long dirtyMS_ = 0;

static uint16_t read16(size_t addr) { return EEPROM.read(addr) | (uint16_t(EEPROM.read(addr+1)) << 8); }
static void write16(size_t addr, uint16_t v) { EEPROM.write(addr, v & 0xff); EEPROM.write(addr+1, v >> 8); }
static void markDirty() { dirty_ = true; dirtyMS_ = millis(); }

static void format() {
  write16(0, MAGIC);
  write16(2, uint16_t(STATE_SIZE));
  EEPROM.write(STATE_FLAG_ADDR, 0);
  EEPROM.write(PARAMS_ADDR, 0);   // empty key: end of the entry list
  markDirty();
}

void dostorage::begin() {
  if(!EEPROM.isValid() || read16(0) != MAGIC || read16(2) != STATE_SIZE) {
    bb::rmt::printf("Storage: empty or of another layout, starting with defaults\n");
    format();
  }
}

void dostorage::step() {
  if(dirty_ && millis() - dirtyMS_ >= STORAGE_COMMIT_DELAY_MS) {
    EEPROM.commit();
    dirty_ = false;
  }
}

bool dostorage::readRemoteState(void* data, size_t size) {
  if(size != STATE_SIZE || EEPROM.read(STATE_FLAG_ADDR) != STATE_VALID) return false;
  for(size_t i=0; i<size; i++) ((uint8_t*)data)[i] = EEPROM.read(STATE_ADDR+i);
  return true;
}

bool dostorage::writeRemoteState(const void* data, size_t size) {
  if(size != STATE_SIZE) return false;
  for(size_t i=0; i<size; i++) EEPROM.write(STATE_ADDR+i, ((const uint8_t*)data)[i]);
  EEPROM.write(STATE_FLAG_ADDR, STATE_VALID);
  markDirty();
  return true;
}

// Address of the entry with this key, or of the end of the list (key[0] == 0). Returns false if the list is
// broken (runs past the end): the parameter area is then reset.
static bool findEntry(const std::string& key, size_t& addr) {
  addr = PARAMS_ADDR;
  while(addr + ENTRY_HEADER <= EEPROM_EMULATION_SIZE && EEPROM.read(addr) != 0) {
    char k[KEY_LEN+1];
    for(size_t i=0; i<KEY_LEN; i++) k[i] = EEPROM.read(addr+i);
    k[KEY_LEN] = 0;
    if(key == k) return true;
    addr += ENTRY_HEADER + read16(addr + KEY_LEN);
  }
  if(addr + ENTRY_HEADER > EEPROM_EMULATION_SIZE) {
    bb::rmt::printf("Storage: parameter area corrupt, resetting it\n");
    EEPROM.write(PARAMS_ADDR, 0);
    markDirty();
    addr = PARAMS_ADDR;
  }
  return false;
}

int dostorage::readParams(const std::string& key, void* data, size_t maxSize) {
  size_t addr;
  if(!findEntry(key, addr)) return -1;
  size_t size = read16(addr + KEY_LEN);
  if(size > maxSize) size = maxSize;
  for(size_t i=0; i<size; i++) ((uint8_t*)data)[i] = EEPROM.read(addr + ENTRY_HEADER + i);
  return int(size);
}

bool dostorage::writeParams(const std::string& key, const void* data, size_t size) {
  if(key.empty() || key.size() >= KEY_LEN) return false;
  size_t addr;
  bool append = true;
  if(findEntry(key, addr)) {
    size_t oldSize = read16(addr + KEY_LEN);
    if(oldSize == size) append = false;   // same size: overwrite in place
    else {
      // Remove the entry by moving the ones after it down, then append the new one at the end
      size_t next = addr + ENTRY_HEADER + oldSize, end = next;
      while(end + ENTRY_HEADER <= EEPROM_EMULATION_SIZE && EEPROM.read(end) != 0) end += ENTRY_HEADER + read16(end + KEY_LEN);
      for(size_t i=0; next+i < end; i++) EEPROM.write(addr+i, EEPROM.read(next+i));
      addr += end - next;
      EEPROM.write(addr, 0);
    }
  }
  if(addr + ENTRY_HEADER + size + 1 > EEPROM_EMULATION_SIZE) {
    bb::rmt::printf("Storage: no room for parameter group \"%s\" (%u bytes)\n", key.c_str(), (unsigned)size);
    return false;
  }
  for(size_t i=0; i<KEY_LEN; i++) EEPROM.write(addr+i, i < key.size() ? key[i] : 0);
  write16(addr + KEY_LEN, uint16_t(size));
  for(size_t i=0; i<size; i++) EEPROM.write(addr + ENTRY_HEADER + i, ((const uint8_t*)data)[i]);
  if(append) EEPROM.write(addr + ENTRY_HEADER + size, 0);   // new end of the list
  markDirty();
  return true;
}
