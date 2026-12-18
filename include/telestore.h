#ifndef TELESTORE_H_INCLUDED
#define TELESTORE_H_INCLUDED

#include <SPI.h>
#include <FS.h>
#include <SD.h>
#include "config.h"

class CStorage {
public:
    virtual bool init() { return true; }
    virtual void uninit() {}
    virtual void log(uint16_t pid, uint8_t values[], uint8_t count);
    virtual void log(uint16_t pid, uint16_t values[], uint8_t count);
    virtual void log(uint16_t pid, uint32_t values[], uint8_t count);
    virtual void log(uint16_t pid, int32_t values[], uint8_t count);
    virtual void log(uint16_t pid, float values[], uint8_t count, const char* fmt = "%f");
    virtual void timestamp(uint32_t ts);
    virtual void purge() { m_samples = 0; }
    virtual uint16_t samples() { return m_samples; }
    virtual void dispatch(const char* buf, byte len);
protected:
    byte checksum(const char* data, int len);
    virtual void header(const char* devid) {}
    virtual void tailer() {}
    int m_samples = 0;
    char m_delimiter = ':';
};

class CStorageRAM: public CStorage {
public:
    void init(char* cache, unsigned int cacheSize)
    {
        m_cacheSize = cacheSize;
        m_cache = cache;
    }
    void uninit()
    {
        if (m_cache) {
            delete m_cache;
            m_cache = 0;
            m_cacheSize = 0;
        }
    }
    void purge() { m_cacheBytes = 0; m_samples = 0; }
    unsigned int length() { return m_cacheBytes; }
    char* buffer() { return m_cache; }
    void dispatch(const char* buf, byte len);
    void header(const char* devid);
    void tailer();
    void untailer();
    // Adopt an already-encoded packet so it can be re-opened with untailer(),
    // extended and re-checksummed. Used by the spool drain to back-stamp a
    // record that was written before a time anchor existed.
    void load(const char* data, unsigned int len);
protected:
    unsigned int m_cacheSize = 0;
    unsigned int m_cacheBytes = 0;
    char* m_cache = 0;
};

// Forward declaration to avoid pulling teleclient.h into the header.
class TeleClientUDP;

// Marker byte introducing a record that still needs back-stamping. A stamped
// record starts with the device ID, which is always alphanumeric, so old
// spool files written by earlier firmware read back unambiguously.
#define SPOOL_MARK_UNSTAMPED 0x00
// Marker + boot ID (4) + capture tick (8), all big-endian.
#define SPOOL_STAMP_PREFIX 13

// Per-outage spool of unsent UDP packets on the SD card.
//
// On a failed transmit the telemetry task hands the encoded packet to
// append(): records are length-prefixed binary blobs (2-byte big-endian
// length, then the exact bytes that would have gone on the wire) and live
// in /SPOOL/<seq>.PKT, one file per outage. endOutage() closes the active
// file on the first successful transmit afterwards; drainOneRecord() then
// walks the oldest file forward, re-sending records throttled by the
// caller.
//
// Records built before this session had a UTC anchor carry no timestamp of
// their own, so they go in via appendUnstamped() with their raw capture tick
// and the boot ID that tick belongs to; drainOneRecord() resolves the tick
// against the anchor and splices the time PIDs in on the way out.
//
// Drain position. Each file being drained has a sidecar /SPOOL/<seq>.POS
// holding the byte offset of the next record to send, saved every
// DRAIN_POS_SAVE_EVERY records and whenever the read handle closes. A closed
// handle, a failed send or a reboot resumes from there instead of from byte
// zero (v1.3.2 and earlier restarted the file, which re-sent some records
// dozens of times).
//
// Rewind on link loss. A send is only "the modem took it", so records drained
// while the link was dying may never have arrived. rewindDrain() moves each
// file touched within the window back to the first record sent inside it. A
// file that reached its end is not deleted straight away: it is "retired"
// (skipped by the drain) until its last send ages out of the window, so a
// rewind can still reach it.
class RecordSpool {
public:
    bool init();
    bool append(const char* data, uint16_t len);
    bool appendUnstamped(const char* data, uint16_t len, uint64_t tickUs);
    void endOutage();          // close active outage file (drain picks it up)
    void closeForStandby();    // flush+close everything before reboot
    bool hasFilesToDrain();    // any spool files awaiting drain
    // `store` is scratch space for back-stamping; it is left purged.
    bool drainOneRecord(TeleClientUDP& tc, CStorageRAM& store);
    // Re-queue every drained record sent in the last `windowMs`. Returns how
    // many spool files were moved back.
    int  rewindDrain(uint32_t windowMs);

private:
    struct Checkpoint { uint32_t ms; uint32_t seq; uint32_t offset; };
    struct Retired    { uint32_t seq; uint32_t ms; };
    static const int MAX_RETIRED = 8;

    bool writeRecord(const uint8_t* prefix, uint8_t prefixLen, const char* data, uint16_t len);
    bool openOutageFile();
    bool openNextDrainFile();
    int  findOldestSeq(uint32_t excludeSeq);
    bool isRetired(uint32_t seq);
    void dropDrainFile(const char* reason);
    void retireDrainFile();
    void expireRetired(uint32_t windowMs);
    void closeDrain(uint32_t offset);
    void saveDrainPos(uint32_t seq, uint32_t offset);
    uint32_t loadDrainPos(uint32_t seq);
    void checkpoint(uint32_t offset);

    File m_outage;
    File m_drain;
    uint32_t m_outageSeq = 0;
    uint32_t m_drainSeq = 0;
    uint32_t m_nextSeq = 1;
    uint32_t m_appendCount = 0;
    uint32_t m_drainSent = 0;          // records sent from the open drain file

    Checkpoint m_cp[DRAIN_CHECKPOINTS];
    int m_cpHead = 0;                  // next slot to write
    int m_cpCount = 0;
    Retired m_retired[MAX_RETIRED];
    int m_retiredCount = 0;
};

// RAM ring of the live packets sent in the last few minutes, exact wire bytes,
// so a link loss can put them back into the spool (see RESEND_WINDOW_MS).
// Oldest entries are overwritten when the byte or entry budget runs out; an
// entry's data is always contiguous.
class SentRing {
public:
    void push(const char* data, uint16_t len, bool stamped, uint64_t tickUs);
    // Append every entry sent within `windowMs` to the spool, oldest first,
    // then empty the ring. Returns the number of records re-spooled.
    int  respool(RecordSpool& spool, uint32_t windowMs);

private:
    struct Entry { uint32_t offset; uint16_t len; bool stamped; uint32_t ms; uint64_t tick; };
    void evictOldest();

    char m_data[SENT_RING_BYTES];
    Entry m_entry[SENT_RING_ENTRIES];
    int m_oldest = 0;                  // index of the oldest entry
    int m_count = 0;
    uint32_t m_writePos = 0;           // next free byte in m_data
};

#endif // TELESTORE_H_INCLUDED
