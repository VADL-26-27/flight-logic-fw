#include "log.h"
#include "spi_board.h"
#include <string.h>

/* Sector 0 is reserved for the existing flash bench test. */
#define LOG_START FLASH_SECTOR_SIZE
#define LOG_EMPTY UINT32_MAX
#define LOG_MAGIC 0x31474F4CU /* "LOG1" in little-endian byte order. */
#define RECORD_BYTES 48U
#define BLOCK_RECORDS 80U
#define IMU2_RECORD_BYTES (4U + IMU2_RAW_BYTES) /* timestamp + raw bytes */

/* Block layout: 6-word header, records, CRC-32.
 * HEADER: count = IMU #2 pre-launch samples, info = IMU #1 pre-launch records.
 * FOOTER: count = IMU #1 records written, info = IMU #1 dropped records.
 * IMU2_GROUND / IMU2_FLIGHT: count = samples, each a u32 timestamp_ms plus
 * the 6 raw output bytes exactly as the H3LIS331DL sent them. */
typedef enum {
  BLOCK_HEADER = 1,
  BLOCK_GROUND,
  BLOCK_FLIGHT,
  BLOCK_FOOTER,
  BLOCK_IMU2_GROUND,
  BLOCK_IMU2_FLIGHT
} BlockKind;

typedef enum {
  LOGGER_PROBING,
  LOGGER_AWAIT_RESUME, /* Must stay below LOGGER_OCCUPIED. */
  LOGGER_CHECKING_SECTOR,
  LOGGER_READY,
  LOGGER_WRITING,
  LOGGER_CLEAR_SCANNING,
  LOGGER_CLEAR_ERASING,
  LOGGER_OCCUPIED,
  LOGGER_DONE,
  LOGGER_FULL,
  LOGGER_ERROR
} LoggerStatus;

_Static_assert(sizeof(float) == 4U, "Log format requires 32-bit floats");
_Static_assert(sizeof(IMURecord) == RECORD_BYTES, "Check record buffer sizing");
_Static_assert(24U + BLOCK_RECORDS * RECORD_BYTES + 4U <= FLASH_SECTOR_SIZE,
               "A log block must fit in one sector");
_Static_assert(24U + IMU2_BUFFER_RECORDS * IMU2_RECORD_BYTES + 4U <=
                   FLASH_SECTOR_SIZE,
               "An IMU #2 block must fit in one sector");

static PreLaunchBuf ground;
static FlightBuf flight[2];
static uint8_t fill_index;
static uint8_t write_index;
static uint32_t flight_offset;
static uint32_t ground_index;
static uint32_t ground_remaining;
static bool started;
static bool finishing;

/* IMU #2 */
static Imu2PreLaunchBuf imu2_ground;
static Imu2FlightBuf imu2_flight[2];
static uint8_t imu2_fill_index;
static uint8_t imu2_write_index;
static uint32_t imu2_ground_index;
static uint32_t imu2_ground_remaining;
static uint32_t imu2_ground_total; /* Pre-launch samples, for the HEADER. */
static uint32_t imu2_records_written;
static volatile uint32_t imu2_dropped_records; /* Inspect in debugger. */
static bool prefer_imu2; /* Take turns when both IMUs have a block ready. */

static flash_t *storage;
static volatile LoggerStatus logger_status; /* Inspect in debugger. */
static volatile uint32_t dropped_records;
static uint32_t sector = LOG_START;
static bool clear_cancelled;
static uint32_t block_sequence;
static uint32_t records_written;
static uint8_t block[FLASH_SECTOR_SIZE];
static BlockKind pending_kind;
static uint32_t pending_records;

typedef enum {
  DUMP_BEGIN,
  DUMP_READ,
  DUMP_WAIT,
  DUMP_TAG,
  DUMP_DATA,
  DUMP_END,
  DUMP_ERROR
} DumpStage;

static ResumeInfo resume_info;
static uint32_t resume_sector; /* Newest used sector. */
static uint32_t resume_sequence;
static uint32_t resume_records;
static uint32_t resume_imu2_records;

static DumpStage dump_stage;
static uint32_t dump_address;
static uint32_t dump_offset;

/* CRC-32 lookup table, built once by logger_init(). Kept in RAM rather than as
 * a const table in flash, because the flash cache is not enabled and every
 * flash read would wait 3 cycles. */
static uint32_t crc_table[256];

static void crc_table_init(void) {
  for (uint32_t n = 0; n < 256U; ++n) {
    uint32_t c = n;
    for (uint32_t bit = 0; bit < 8U; ++bit)
      c = (c >> 1) ^ ((c & 1U) ? 0xEDB88320U : 0U);
    crc_table[n] = c;
  }
}

/* The firmware builds at -O0. These helpers run over a whole 4 KiB block in
 * one main-loop pass, and at -O0 that pass took about 16 ms, long enough for
 * IMU #2 (no FIFO, 400 Hz) to overwrite about 6 samples each block. They only
 * touch the block buffer and their arguments (no hardware or interrupt
 * state), so optimizing them cannot change behavior, only speed. */
#pragma GCC push_options
#pragma GCC optimize("O2")

static void put_word(uint32_t *length, uint32_t value) {
  for (uint32_t shift = 0; shift < 32U; shift += 8U)
    block[(*length)++] = (uint8_t)(value >> shift);
}

static void put_record(uint32_t *length, const IMURecord *record) {
  const float values[] = {
      record->rawPacket.yaw,      record->rawPacket.pitch,
      record->rawPacket.roll,     record->rawPacket.ax,
      record->rawPacket.ay,       record->rawPacket.az,
      record->rawPacket.pressure, record->postKf.altitude,
      record->postKf.velocity,    record->postKf.acceleration,
  };
  put_word(length, record->timestamp_ms);
  for (uint32_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
    uint32_t bits;
    memcpy(&bits, &values[i], sizeof(bits));
    put_word(length, bits);
  }
  put_word(length, (uint32_t)record->flightState);
}

static void put_imu2_record(uint32_t *length, const Imu2Sample *sample) {
  put_word(length, sample->timestamp_ms);
  memcpy(&block[*length], sample->raw, IMU2_RAW_BYTES);
  *length += IMU2_RAW_BYTES;
}

/* Standard CRC-32 (same result as the bit-by-bit version and Python's
 * zlib.crc32): one table lookup per byte instead of 8 shift/XOR steps. */
static uint32_t block_crc(uint32_t length) {
  uint32_t crc = UINT32_MAX;
  for (uint32_t i = 0; i < length; ++i)
    crc = (crc >> 8) ^ crc_table[(crc ^ block[i]) & 0xFFU];
  return ~crc;
}

static bool sector_is_blank(void) {
  for (uint32_t i = 0; i < sizeof(block); ++i) {
    if (block[i] != 0xFFU)
      return false;
  }
  return true;
}

#pragma GCC pop_options

/* Boot-time log scan and resume. Not hot paths, so left at the default
 * optimization level. */
static bool read_blocking(uint32_t address, uint8_t *data, uint32_t len) {
  if (!flash_read(storage, address, data, len))
    return false;

  uint32_t start = now_ms();
  while (storage->busy) {
    spi_poll(storage->spi); /* flash_poll() waits for SPI completion. */
    flash_poll(storage);
    /* An IMU #2 transfer already in flight holds the shared bus until its
     * result is taken, which would stall this read. */
    imu2_poll(&imu2);
    /* Feed the watchdog here if it is running. */
    if ((uint32_t)(now_ms() - start) > 500U)
      return false;
  }
  bool ok = storage->result == FLASH_RESULT_OK;
  return flash_ack_result(storage) && ok;
}

static uint32_t get_word(uint32_t offset) {
  return (uint32_t)block[offset] | ((uint32_t)block[offset + 1U] << 8) |
         ((uint32_t)block[offset + 2U] << 16) |
         ((uint32_t)block[offset + 3U] << 24);
}

static float get_float(uint32_t offset) {
  uint32_t bits = get_word(offset);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

/* Runs once after the probe. Scans the sector headers to find the end of the
 * log. Returns LOGGER_AWAIT_RESUME if the log was cut off mid-flight (main
 * decides via logger_set_resume()), LOGGER_CHECKING_SECTOR for a normal
 * startup, or LOGGER_ERROR on a flash read error. */
static LoggerStatus logger_resume(void) {
  uint32_t last_sector = LOG_EMPTY; /* Newest used sector, any kind. */
  uint32_t last_kind = 0;
  uint32_t last_seq = 0;
  uint32_t last_data_sector = LOG_EMPTY; /* Newest GROUND/FLIGHT block. */
  uint32_t last_data_count = 0;
  uint32_t first_ground_sector = LOG_EMPTY;
  uint32_t total_records = 0;
  uint32_t total_imu2_records = 0;

  memset(&resume_info, 0, sizeof(resume_info));

  /* 1. Walk the sector headers until the first blank sector. */
  for (uint32_t addr = LOG_START; addr < FLASH_CAPACITY_BYTES;
       addr += FLASH_SECTOR_SIZE) {
    if (!read_blocking(addr, block, 24U))
      return LOGGER_ERROR;

    uint32_t magic = get_word(0);
    if (magic == LOG_EMPTY)
      break; /* Blank: end of the log. */
    last_sector = addr;
    if (magic != LOG_MAGIC)
      continue; /* Torn or corrupt: count as used and skip. */

    uint32_t kind = get_word(4);
    uint32_t count = get_word(16);
    if ((kind == BLOCK_GROUND || kind == BLOCK_FLIGHT) && count > 0U &&
        count <= BLOCK_RECORDS) {
      total_records += count;
      last_data_sector = addr;
      last_data_count = count;
      if (kind == BLOCK_GROUND && first_ground_sector == LOG_EMPTY)
        first_ground_sector = addr;
    }
    if ((kind == BLOCK_IMU2_GROUND || kind == BLOCK_IMU2_FLIGHT) &&
        count > 0U && count <= IMU2_BUFFER_RECORDS)
      total_imu2_records += count;
    last_kind = kind;
    last_seq = get_word(12);
  }

  /* 2. Empty log, or flight already finished: normal startup. */
  if (last_sector == LOG_EMPTY || last_kind == BLOCK_FOOTER)
    return LOGGER_CHECKING_SECTOR;

  /* 3. Cut off mid-flight. Read the newest record and the ground pressure.
   * Blocks are only written after launch, so a log with no data block yet
   * (reset right after the HEADER) still means LAUNCH. */
  resume_info.flight_state = LAUNCH;
  if (last_data_sector != LOG_EMPTY) {
    uint32_t addr =
        last_data_sector + 24U + (last_data_count - 1U) * RECORD_BYTES;
    if (!read_blocking(addr, block, RECORD_BYTES))
      return LOGGER_ERROR;
    resume_info.timestamp_ms = get_word(0);
    resume_info.altitude = get_float(32);
    resume_info.velocity = get_float(36);
    resume_info.flight_state = get_word(44);
  }

  if (first_ground_sector != LOG_EMPTY) {
    if (!read_blocking(first_ground_sector + 24U + 28U, block, 4U))
      return LOGGER_ERROR;
    float pressure = get_float(0);
    resume_info.ground_valid = pressure > 10.0f && pressure < 120.0f;
    resume_info.ground_pressure = pressure;
  }

  resume_sector = last_sector;
  resume_sequence = last_seq;
  resume_records = total_records;
  resume_imu2_records = total_imu2_records;
  return LOGGER_AWAIT_RESUME;
}

bool logger_booting(void) { return logger_status == LOGGER_PROBING; }

bool logger_get_resume_info(ResumeInfo *out) {
  if (out == NULL || logger_status != LOGGER_AWAIT_RESUME)
    return false;
  *out = resume_info;
  return true;
}

void logger_set_resume(bool resume) {
  if (logger_status != LOGGER_AWAIT_RESUME)
    return;

  if (!resume) {
    /* Normal startup: the interrupted log reads OCCUPIED. */
    sector = LOG_START;
    logger_status = LOGGER_CHECKING_SECTOR;
    return;
  }

  /* Continue in the next blank sector without a second HEADER block. */
  sector = resume_sector + FLASH_SECTOR_SIZE;
  block_sequence = resume_sequence + 1U;
  records_written = resume_records;
  ground_remaining = 0;
  flight[0].count = flight[1].count = 0;
  flight[0].state = flight[1].state = LOG_BUF_FREE;
  fill_index = write_index = 0;
  flight_offset = 0;
  dropped_records = 0;

  /* IMU #2: RAM buffers were lost in the reset; start empty. The ground ring
   * is frozen because started is true. */
  imu2_records_written = resume_imu2_records;
  imu2_ground_remaining = imu2_ground_total = 0;
  imu2_flight[0].count = imu2_flight[1].count = 0;
  imu2_flight[0].state = imu2_flight[1].state = LOG_BUF_FREE;
  imu2_fill_index = imu2_write_index = 0;
  imu2_dropped_records = 0;
  prefer_imu2 = false;

  started = true;
  finishing = false;
  logger_status = sector >= FLASH_CAPACITY_BYTES ? LOGGER_FULL : LOGGER_READY;
}

static void write_block(BlockKind kind, uint32_t count, uint32_t info) {
  uint32_t length = 0;
  /* Six little-endian words, records for data blocks, then CRC-32.
   * info: standby record count in the header, dropped records in the footer.
   * count: payload record count for data, total stored records for the footer.
   */
  put_word(&length, LOG_MAGIC);
  put_word(&length, kind);
  put_word(&length, LOG_START);
  put_word(&length, block_sequence);
  put_word(&length, count);
  put_word(&length, info);
  if (kind == BLOCK_GROUND) {
    for (uint32_t i = 0; i < count; ++i)
      put_record(&length,
                 &ground.records[(ground_index + i) % PRELAUNCH_RECORDS]);
  } else if (kind == BLOCK_FLIGHT) {
    for (uint32_t i = 0; i < count; ++i)
      put_record(&length, &flight[write_index].records[flight_offset + i]);
  } else if (kind == BLOCK_IMU2_GROUND) {
    for (uint32_t i = 0; i < count; ++i)
      put_imu2_record(
          &length,
          &imu2_ground.records[(imu2_ground_index + i) % IMU2_PRELAUNCH_RECORDS]);
  } else if (kind == BLOCK_IMU2_FLIGHT) {
    for (uint32_t i = 0; i < count; ++i)
      put_imu2_record(&length, &imu2_flight[imu2_write_index].records[i]);
  }
  put_word(&length, block_crc(length));

  if (!flash_program(storage, sector, block, length)) {
    logger_status = LOGGER_ERROR;
    return;
  }
  pending_kind = kind;
  pending_records = count;
  if (kind == BLOCK_FLIGHT)
    flight[write_index].state = LOG_BUF_WRITING;
  else if (kind == BLOCK_IMU2_FLIGHT)
    imu2_flight[imu2_write_index].state = LOG_BUF_WRITING;
  logger_status = LOGGER_WRITING;
}

static void write_complete(void) {
  if (pending_kind == BLOCK_FOOTER) {
    logger_status = LOGGER_DONE;
    return;
  }
  if (pending_kind == BLOCK_GROUND) {
    ground_index = (ground_index + pending_records) % PRELAUNCH_RECORDS;
    ground_remaining -= pending_records;
    records_written += pending_records;
  } else if (pending_kind == BLOCK_FLIGHT) {
    FlightBuf *buffer = &flight[write_index];
    flight_offset += pending_records;
    records_written += pending_records;
    if (flight_offset == buffer->count) {
      buffer->count = 0;
      buffer->state = LOG_BUF_FREE;
      flight_offset = 0;
      write_index ^= 1U;
    }
  } else if (pending_kind == BLOCK_IMU2_GROUND) {
    imu2_ground_index =
        (imu2_ground_index + pending_records) % IMU2_PRELAUNCH_RECORDS;
    imu2_ground_remaining -= pending_records;
    imu2_records_written += pending_records;
  } else if (pending_kind == BLOCK_IMU2_FLIGHT) {
    /* An IMU #2 flight buffer always fits in one block. */
    Imu2FlightBuf *buffer = &imu2_flight[imu2_write_index];
    imu2_records_written += pending_records;
    buffer->count = 0;
    buffer->state = LOG_BUF_FREE;
    imu2_write_index ^= 1U;
  }
  ++block_sequence;
  sector += FLASH_SECTOR_SIZE;
  logger_status = LOGGER_CHECKING_SECTOR;
}

void logger_init(flash_t *device) {
  storage = device;
  crc_table_init();
  logger_status = flash_probe(storage) ? LOGGER_PROBING : LOGGER_ERROR;
}

bool logger_request_clear(void) {
  if (!storage->initialized || storage->busy ||
      storage->result != FLASH_RESULT_NONE)
    return false;

  switch (logger_status) {
  case LOGGER_READY:
    if (started)
      return false;
    break;
  case LOGGER_OCCUPIED:
  case LOGGER_DONE:
  case LOGGER_FULL:
  case LOGGER_ERROR:
    break;
  default:
    return false;
  }

  sector = LOG_START;
  clear_cancelled = false;
  logger_status = LOGGER_CLEAR_SCANNING;
  return true;
}

const char *logger_status_reply(void) {
  switch (logger_status) {
  case LOGGER_READY:
    return started ? "LOG RECORDING\r\n" : "LOG READY\r\n";
  case LOGGER_WRITING:
    return "LOG RECORDING\r\n";
  case LOGGER_PROBING:
  case LOGGER_AWAIT_RESUME:
  case LOGGER_CHECKING_SECTOR:
    return "LOG CHECKING\r\n";
  case LOGGER_CLEAR_SCANNING:
  case LOGGER_CLEAR_ERASING:
    return "LOG CLEARING\r\n";
  case LOGGER_OCCUPIED:
    return "LOG OCCUPIED\r\n";
  case LOGGER_DONE:
    return "LOG COMPLETE\r\n";
  case LOGGER_FULL:
    return "LOG FULL\r\n";
  default:
    return "LOG ERROR\r\n";
  }
}

static void clear_complete(void) {
  flight[0].count = flight[1].count = 0;
  flight[0].state = flight[1].state = LOG_BUF_FREE;
  fill_index = write_index = 0;
  flight_offset = block_sequence = records_written = dropped_records = 0;
  imu2_flight[0].count = imu2_flight[1].count = 0;
  imu2_flight[0].state = imu2_flight[1].state = LOG_BUF_FREE;
  imu2_fill_index = imu2_write_index = 0;
  imu2_ground_remaining = imu2_ground_total = 0;
  imu2_records_written = imu2_dropped_records = 0;
  prefer_imu2 = false;
  memset(&resume_info, 0, sizeof(resume_info));
  resume_sector = resume_sequence = resume_records = resume_imu2_records = 0;
  started = finishing = false;
  logger_status = LOGGER_READY;
}

bool logger_request_dump(void) {
  if (!storage->initialized || storage->busy ||
      storage->result != FLASH_RESULT_NONE || logger_status < LOGGER_OCCUPIED)
    return false;

  dump_address = LOG_START;
  dump_stage = DUMP_BEGIN;
  return true;
}

/* Wire format: banner, 'D' + 4096 bytes per sector, then 'E' or 'X'. */
bool logger_dump_poll(bool (*send)(const uint8_t *, uint32_t)) {
  static const uint8_t banner[] = "\r\nLOG DUMP 1\r\n";
  switch (dump_stage) {
  case DUMP_BEGIN:
    if (send(banner, sizeof(banner) - 1U))
      dump_stage = DUMP_READ;
    break;
  case DUMP_READ:
    if (dump_address == FLASH_CAPACITY_BYTES)
      dump_stage = DUMP_END;
    else if (flash_read(storage, dump_address, block, sizeof(block)))
      dump_stage = DUMP_WAIT;
    else
      dump_stage = DUMP_ERROR;
    break;
  case DUMP_WAIT:
    if (!storage->busy) {
      bool ok = storage->result == FLASH_RESULT_OK;
      if (!flash_ack_result(storage) || !ok)
        dump_stage = DUMP_ERROR;
      else
        dump_stage = sector_is_blank() ? DUMP_END : DUMP_TAG;
    }
    break;
  case DUMP_TAG:
    if (send((const uint8_t *)"D", 1U)) {
      dump_offset = 0;
      dump_stage = DUMP_DATA;
    }
    break;
  case DUMP_DATA: {
    uint32_t length = sizeof(block) - dump_offset;
    if (length > 64U)
      length = 64U;
    if (send(block + dump_offset, length)) {
      dump_offset += length;
      if (dump_offset == sizeof(block)) {
        dump_address += FLASH_SECTOR_SIZE;
        dump_stage = DUMP_READ;
      }
    }
    break;
  }
  case DUMP_END:
    return send((const uint8_t *)"E", 1U);
  case DUMP_ERROR:
    return send((const uint8_t *)"X", 1U);
  }
  return false;
}

void logger_push_ground(const IMURecord *record) {
  ground.records[ground.next_write] = *record;
  ground.next_write = (ground.next_write + 1U) % PRELAUNCH_RECORDS;
  if (ground.count < PRELAUNCH_RECORDS)
    ++ground.count;
}

void logger_start(void) {
  if (logger_status == LOGGER_CLEAR_SCANNING ||
      logger_status == LOGGER_CLEAR_ERASING) {
    clear_cancelled = true;
    return;
  }
  if (logger_status >= LOGGER_OCCUPIED)
    return;
  if (started)
    return; /* Resumed after a reset: ground data was already logged. */

  ground_index = (ground.next_write + PRELAUNCH_RECORDS - ground.count) %
                 PRELAUNCH_RECORDS;
  ground_remaining = ground.count;

  imu2_ground_index =
      (imu2_ground.next_write + IMU2_PRELAUNCH_RECORDS - imu2_ground.count) %
      IMU2_PRELAUNCH_RECORDS;
  imu2_ground_remaining = imu2_ground_total = imu2_ground.count;
  started = true;
}

void logger_push_imu2_ground(const Imu2Sample *sample) {
  if (started)
    return; /* Pre-launch ring is frozen once logging starts. */
  imu2_ground.records[imu2_ground.next_write] = *sample;
  imu2_ground.next_write = (imu2_ground.next_write + 1U) % IMU2_PRELAUNCH_RECORDS;
  if (imu2_ground.count < IMU2_PRELAUNCH_RECORDS)
    ++imu2_ground.count;
}

void logger_push_imu2_flight(const Imu2Sample *sample) {
  if (!started || finishing || logger_status >= LOGGER_OCCUPIED)
    return;

  Imu2FlightBuf *buffer = &imu2_flight[imu2_fill_index];
  if (buffer->state != LOG_BUF_FREE && buffer->state != LOG_BUF_FILLING) {
    ++imu2_dropped_records; /* Both buffers waiting on the flash. */
    return;
  }
  buffer->state = LOG_BUF_FILLING;
  buffer->records[buffer->count++] = *sample;
  if (buffer->count == IMU2_BUFFER_RECORDS) {
    buffer->state = LOG_BUF_READY;
    imu2_fill_index ^= 1U;
  }
}

void logger_push_flight(const IMURecord *record) {
  if (!started || logger_status >= LOGGER_OCCUPIED)
    return;

  FlightBuf *buffer = &flight[fill_index];
  if (buffer->state != LOG_BUF_FREE && buffer->state != LOG_BUF_FILLING) {
    ++dropped_records;
    return;
  }
  buffer->state = LOG_BUF_FILLING;
  buffer->records[buffer->count++] = *record;
  if (buffer->count == FLIGHT_BUFFER_RECORDS) {
    buffer->state = LOG_BUF_READY;
    fill_index ^= 1U;
  }
}

void logger_finish(void) {
  if (!started || logger_status >= LOGGER_OCCUPIED)
    return;

  if (flight[fill_index].state == LOG_BUF_FILLING)
    flight[fill_index].state = LOG_BUF_READY;
  if (imu2_flight[imu2_fill_index].state == LOG_BUF_FILLING)
    imu2_flight[imu2_fill_index].state = LOG_BUF_READY;
  finishing = true;
}

void logger_poll(void) {
  if (logger_status >= LOGGER_OCCUPIED || storage->busy)
    return;

  if (storage->result != FLASH_RESULT_NONE) {
    bool ok = storage->result == FLASH_RESULT_OK;
    if (!flash_ack_result(storage) || !ok) {
      logger_status = LOGGER_ERROR;
      return;
    }
    if (clear_cancelled) {
      logger_status = LOGGER_ERROR;
      return;
    }
    switch (logger_status) {
    case LOGGER_PROBING:
      /* Probe acked and flash idle: scan for an interrupted log. */
      logger_status = logger_resume();
      break;
    case LOGGER_CHECKING_SECTOR:
      logger_status = sector_is_blank() ? LOGGER_READY : LOGGER_OCCUPIED;
      break;
    case LOGGER_CLEAR_SCANNING: {
      bool blank = sector_is_blank();
      if (!blank)
        sector += FLASH_SECTOR_SIZE;
      if (blank || sector == FLASH_CAPACITY_BYTES) {
        if (sector == LOG_START) {
          clear_complete();
        } else {
          /* Erase backwards so a reset leaves a discoverable prefix. */
          sector -= FLASH_SECTOR_SIZE;
          logger_status = LOGGER_CLEAR_ERASING;
        }
      }
      break;
    }
    case LOGGER_CLEAR_ERASING:
      if (sector == LOG_START)
        clear_complete();
      else
        sector -= FLASH_SECTOR_SIZE;
      break;
    case LOGGER_WRITING:
      write_complete();
      break;
    default:
      logger_status = LOGGER_ERROR;
      return;
    }
  }

  if (clear_cancelled) {
    logger_status = LOGGER_ERROR;
    return;
  }

  if (logger_status == LOGGER_CLEAR_ERASING) {
    if (!flash_erase_sector(storage, sector))
      logger_status = LOGGER_ERROR;
    return;
  }

  if (logger_status == LOGGER_CHECKING_SECTOR ||
      logger_status == LOGGER_CLEAR_SCANNING) {
    if (sector >= FLASH_CAPACITY_BYTES)
      logger_status = LOGGER_FULL;
    else if (!flash_read(storage, sector, block, sizeof(block)))
      logger_status = LOGGER_ERROR;
    return;
  }

  if (logger_status != LOGGER_READY || !started)
    return;

  if (block_sequence == 0U) {
    write_block(BLOCK_HEADER, imu2_ground_total, ground.count);
    return;
  }

  /* Each IMU's ground data is written before its flight data. When both
   * IMUs have a block waiting they take turns, so neither starves. */
  FlightBuf *buffer = &flight[write_index];
  bool imu1_work = ground_remaining != 0U ||
                   buffer->state == LOG_BUF_READY ||
                   buffer->state == LOG_BUF_WRITING;
  Imu2FlightBuf *buffer2 = &imu2_flight[imu2_write_index];
  bool imu2_work = imu2_ground_remaining != 0U ||
                   buffer2->state == LOG_BUF_READY ||
                   buffer2->state == LOG_BUF_WRITING;

  if (imu2_work && (!imu1_work || prefer_imu2)) {
    prefer_imu2 = false;
    if (imu2_ground_remaining != 0U) {
      uint32_t count = imu2_ground_remaining < IMU2_BUFFER_RECORDS
                           ? imu2_ground_remaining
                           : IMU2_BUFFER_RECORDS;
      write_block(BLOCK_IMU2_GROUND, count, 0U);
    } else {
      write_block(BLOCK_IMU2_FLIGHT, buffer2->count, 0U);
    }
  } else if (imu1_work) {
    prefer_imu2 = true;
    if (ground_remaining != 0U) {
      uint32_t count =
          ground_remaining < BLOCK_RECORDS ? ground_remaining : BLOCK_RECORDS;
      write_block(BLOCK_GROUND, count, 0U);
    } else {
      uint32_t remaining = buffer->count - flight_offset;
      uint32_t count = remaining < BLOCK_RECORDS ? remaining : BLOCK_RECORDS;
      write_block(BLOCK_FLIGHT, count, 0U);
    }
  } else if (finishing) {
    write_block(BLOCK_FOOTER, records_written, dropped_records);
  }
}
