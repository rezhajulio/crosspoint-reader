#include "OtaBootSwitch.h"

#include <Logging.h>
#include <esp_rom_crc.h>
#include <esp_ota_ops.h>
#include <spi_flash_mmap.h>
#include <string.h>

namespace ota_boot {

uint32_t computeSeqCrc(uint32_t seq) {
  return esp_rom_crc32_le(UINT32_MAX, reinterpret_cast<const uint8_t*>(&seq), kOtaSeqCrcLen);
}

bool switchTo(const esp_partition_t* dest, uint32_t otaState) {
  if (!dest) return false;

  const esp_partition_t* otadata =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, nullptr);
  if (!otadata) {
    LOG_ERR("BOOT", "otadata partition not found");
    return false;
  }
  if (otadata->size < 2 * SPI_FLASH_SEC_SIZE) {
    LOG_ERR("BOOT", "otadata too small: %u", static_cast<unsigned>(otadata->size));
    return false;
  }

  SelectEntry slots[2] = {};
  if (esp_partition_read(otadata, 0, &slots[0], sizeof(SelectEntry)) != ESP_OK ||
      esp_partition_read(otadata, SPI_FLASH_SEC_SIZE, &slots[1], sizeof(SelectEntry)) != ESP_OK) {
    LOG_ERR("BOOT", "otadata read failed");
    return false;
  }

  // Pick the slot with valid CRC and highest seq, ignoring INVALID/ABORTED.
  int activeIdx = -1;
  uint32_t activeSeq = 0;
  for (int i = 0; i < 2; ++i) {
    if (slots[i].ota_seq == 0xFFFFFFFFu) continue;
    if (slots[i].crc != computeSeqCrc(slots[i].ota_seq)) continue;
    if (slots[i].ota_state == kOtaImgInvalid || slots[i].ota_state == kOtaImgAborted) continue;
    if (activeIdx < 0 || slots[i].ota_seq > activeSeq) {
      activeIdx = i;
      activeSeq = slots[i].ota_seq;
    }
  }
  LOG_INF("BOOT", "otadata: active slot=%d seq=%u", activeIdx, static_cast<unsigned>(activeSeq));

  // ota_seq encoding: (seq - 1) % NUM_OTA_PARTITIONS picks the partition.
  const uint32_t destOtaIdx =
      static_cast<uint32_t>(dest->subtype) - static_cast<uint32_t>(ESP_PARTITION_SUBTYPE_APP_OTA_0);
  if (destOtaIdx > 15) {
    LOG_ERR("BOOT", "dest is not an OTA app partition (subtype=0x%02X)", dest->subtype);
    return false;
  }

  // Find smallest seq > activeSeq such that (seq-1) % 2 == destOtaIdx,
  // assuming 2 OTA partitions (matches our partitions.csv with ota_0 + ota_1).
  uint32_t newSeq = activeSeq + 1;
  while (((newSeq - 1u) % 2u) != (destOtaIdx % 2u)) ++newSeq;

  SelectEntry next = {};
  next.ota_seq = newSeq;
  memset(next.seq_label, 0xFF, sizeof(next.seq_label));
  next.ota_state = otaState;
  next.crc = computeSeqCrc(next.ota_seq);

  // Write to the OTHER slot (so the bootloader sees a higher seq there).
  const int targetSlot = (activeIdx == 0) ? 1 : 0;
  const size_t targetOff = static_cast<size_t>(targetSlot) * SPI_FLASH_SEC_SIZE;

  if (esp_partition_erase_range(otadata, targetOff, SPI_FLASH_SEC_SIZE) != ESP_OK) {
    LOG_ERR("BOOT", "otadata erase failed (slot=%d)", targetSlot);
    return false;
  }
  if (esp_partition_write(otadata, targetOff, &next, sizeof(next)) != ESP_OK) {
    LOG_ERR("BOOT", "otadata write failed (slot=%d)", targetSlot);
    return false;
  }

  LOG_INF("BOOT", "otadata: wrote slot=%d seq=%u crc=0x%08x -> %s", targetSlot, static_cast<unsigned>(newSeq),
          static_cast<unsigned>(next.crc), dest->label);
  return true;
}


namespace {
// esp_app_desc_t sits at image offset 0x20: magic 0xABCD5432, version[32]
// at +16, project_name[32] at +48. Same probe the Switch firmware menu uses.
bool readProjectName(const esp_partition_t* part, char* out, size_t cap) {
  uint8_t header[0x20 + 80] = {};
  if (!part || esp_partition_read(part, 0, header, sizeof(header)) != ESP_OK || header[0] != 0xE9) return false;
  uint32_t descMagic = 0;
  memcpy(&descMagic, header + 0x20, sizeof(descMagic));
  if (descMagic != 0xABCD5432u) return false;
  char name[33] = {};
  memcpy(name, header + 0x20 + 48, 32);
  if (name[0] == '\0' || name[0] == static_cast<char>(0xFF)) return false;
  if (out && cap) {
    strncpy(out, name, cap - 1);
    out[cap - 1] = '\0';
  }
  return true;
}
}  // namespace

bool slotHoldsForeignFirmware(const esp_partition_t* dest, char* nameOut, size_t nameCap) {
  char destName[33] = {};
  if (!readProjectName(dest, destName, sizeof(destName))) return false;
  char ownName[33] = {};
  if (readProjectName(esp_ota_get_running_partition(), ownName, sizeof(ownName)) &&
      strcmp(destName, ownName) == 0) {
    return false;
  }
  if (nameOut && nameCap) {
    strncpy(nameOut, destName, nameCap - 1);
    nameOut[nameCap - 1] = '\0';
  }
  return true;
}

}  // namespace ota_boot
