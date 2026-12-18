#include <FreematicsPlus.h>
#include "config.h"
#include "telestore.h"
#include "teleclient.h"
#include "timeanchor.h"

void CStorage::log(uint16_t pid, uint8_t values[], uint8_t count)
{
    char buf[256];
    byte n = snprintf(buf, sizeof(buf), "%X%c%u", pid, m_delimiter, (unsigned int)values[0]);
    for (byte m = 1; m < count; m++) {
        n += snprintf(buf + n, sizeof(buf) - n, ";%u", (unsigned int)values[m]);
    }
    dispatch(buf, n);
}

void CStorage::log(uint16_t pid, uint16_t values[], uint8_t count)
{
    char buf[256];
    byte n = snprintf(buf, sizeof(buf), "%X%c%u", pid, m_delimiter, (unsigned int)values[0]);
    for (byte m = 1; m < count; m++) {
        n += snprintf(buf + n, sizeof(buf) - n, ";%u", (unsigned int)values[m]);
    }
    dispatch(buf, n);
}

void CStorage::log(uint16_t pid, uint32_t values[], uint8_t count)
{
    char buf[256];
    byte n = snprintf(buf, sizeof(buf), "%X%c%u", pid, m_delimiter, values[0]);
    for (byte m = 1; m < count; m++) {
        n += snprintf(buf + n, sizeof(buf) - n, ";%u", values[m]);
    }
    dispatch(buf, n);
}

void CStorage::log(uint16_t pid, int32_t values[], uint8_t count)
{
    char buf[256];
    byte n = snprintf(buf, sizeof(buf), "%X%c%d", pid, m_delimiter, values[0]);
    for (byte m = 1; m < count; m++) {
        n += snprintf(buf + n, sizeof(buf) - n, ";%d", values[m]);
    }
    dispatch(buf, n);
}

void CStorage::log(uint16_t pid, float values[], uint8_t count, const char* fmt)
{
    char buf[256];
    char *p = buf + snprintf(buf, sizeof(buf), "%X%c", pid, m_delimiter);
    for (byte m = 0; m < count && (p - buf) < sizeof(buf) - 3; m++) {
        if (m > 0) *(p++) = ';';
        int l = snprintf(p, sizeof(buf) - (p - buf), fmt, values[m]);
        char *q = strchr(p, '.');
        if (q && atoi(q + 1) == 0) {
            *q = 0;
            if (*p == '-' && *(p + 1) == '0') {
                *p = '0';
                *(++p) = 0;
            } else {
                p = q;
            }
        } else {
            p += l;
        }
    }
    dispatch(buf, (int)(p - buf));
}

void CStorage::timestamp(uint32_t ts)
{
    log(PID_TIMESTAMP, &ts, 1);
}

void CStorage::dispatch(const char* buf, byte len)
{
    // output data via serial
    Serial.write((uint8_t*)buf, len);
    Serial.write(' ');
    m_samples++;
}

byte CStorage::checksum(const char* data, int len)
{
    byte sum = 0;
    for (int i = 0; i < len; i++) sum += data[i];
    return sum;
}

void CStorageRAM::dispatch(const char* buf, byte len)
{
    // reserve some space for checksum
    int remain = m_cacheSize - m_cacheBytes - len - 3;
    if (remain < 0) {
        // m_cache full
        return;
    }
    // store data in m_cache
    memcpy(m_cache + m_cacheBytes, buf, len);
    m_cacheBytes += len;
    m_cache[m_cacheBytes++] = ',';
    m_samples++;
}

void CStorageRAM::header(const char* devid)
{
    m_cacheBytes = sprintf(m_cache, "%s#", devid);
}

void CStorageRAM::tailer()
{
    if (m_cache[m_cacheBytes - 1] == ',') m_cacheBytes--;
    m_cacheBytes += sprintf(m_cache + m_cacheBytes, "*%X", (unsigned int)checksum(m_cache, m_cacheBytes));
}

void CStorageRAM::untailer()
{
    char *p = strrchr(m_cache, '*');
    if (p) {
        *p = ',';
        m_cacheBytes = p + 1 - m_cache;
    }
}

void CStorageRAM::load(const char* data, unsigned int len)
{
    if (len >= m_cacheSize) len = m_cacheSize - 1;
    memcpy(m_cache, data, len);
    m_cache[len] = 0;   // untailer() scans for '*', so the cache must be a string
    m_cacheBytes = len;
    m_samples = 0;
}

/*******************************************************************************
  RecordSpool — per-outage SD spool of unsent UDP packets.
*******************************************************************************/

// Use a monotonic sequence number rather than a wall-clock timestamp for the
// filename, so the scheme is robust before time(NULL) is set (LOGIN sets it).
// Oldest-first drain = lowest sequence number first; PID_ABS_TIME riding in
// the packet payload carries the absolute capture time.
static inline void spoolPath(char* out, size_t cap, uint32_t seq)
{
    snprintf(out, cap, "/SPOOL/%u.PKT", (unsigned int)seq);
}

// Sidecar holding the drain offset of /SPOOL/<seq>.PKT.
static inline void posPath(char* out, size_t cap, uint32_t seq)
{
    snprintf(out, cap, "/SPOOL/%u.POS", (unsigned int)seq);
}

// Parse a directory entry name ("/SPOOL/12.PKT" or "12.PKT") into its sequence
// number and whether it is a .PKT spool file. 0 means not a spool name.
static uint32_t spoolSeqOf(const char* fullName, bool& isPkt)
{
    const char* name = strrchr(fullName, '/');
    name = name ? name + 1 : fullName;
    const char* dot = strrchr(name, '.');
    isPkt = dot && strcasecmp(dot, ".PKT") == 0;
    return (uint32_t)atoi(name);
}

bool RecordSpool::init()
{
    SPI.begin();
    if (!SD.begin(PIN_SD_CS, SPI, SPI_FREQ)) {
        Serial.println("NO SD CARD");
        return false;
    }
    unsigned int total = SD.totalBytes() >> 20;
    unsigned int used  = SD.usedBytes()  >> 20;
    Serial.print("SD:");
    Serial.print(total);
    Serial.print(" MB total, ");
    Serial.print(used);
    Serial.println(" MB used");

    if (!SD.exists("/SPOOL")) SD.mkdir("/SPOOL");

    // Scan existing /SPOOL/*.PKT to choose the next sequence number. Pre-existing
    // files are orphans from a previous outage that did not get drained — leave
    // them in place so drainOneRecord() picks them up later, resuming from their
    // .POS sidecar. A .POS also counts toward the next sequence so a stale one
    // can never be inherited by a new outage file.
    File root = SD.open("/SPOOL");
    uint32_t maxSeq = 0;
    int orphans = 0;
    if (root) {
        File f;
        while ((f = root.openNextFile())) {
            bool isPkt;
            uint32_t n = spoolSeqOf(f.name(), isPkt);
            if (n > maxSeq) maxSeq = n;
            if (n > 0 && isPkt) orphans++;
            f.close();
        }
        root.close();
    }
    m_nextSeq = maxSeq + 1;
    if (orphans) {
        Serial.print("[SPOOL] ");
        Serial.print(orphans);
        Serial.println(" orphan file(s) pending drain");
    }
    return true;
}

bool RecordSpool::openOutageFile()
{
    if (m_outage) return true;
    char path[32];
    spoolPath(path, sizeof(path), m_nextSeq);
    m_outage = SD.open(path, FILE_WRITE);
    if (!m_outage) {
        Serial.print("[SPOOL] open fail: ");
        Serial.println(path);
        return false;
    }
    m_outageSeq = m_nextSeq++;
    m_appendCount = 0;
    Serial.print("[SPOOL] outage start ");
    Serial.println(path);
    return true;
}

bool RecordSpool::writeRecord(const uint8_t* prefix, uint8_t prefixLen, const char* data, uint16_t len)
{
    if (len == 0) return true;
    if (!m_outage && !openOutageFile()) return false;
    uint16_t total = prefixLen + len;
    uint8_t hdr[2] = { (uint8_t)(total >> 8), (uint8_t)(total & 0xFF) };
    if (m_outage.write(hdr, 2) != 2) return false;
    if (prefixLen && m_outage.write(prefix, prefixLen) != (int)prefixLen) return false;
    if (m_outage.write((const uint8_t*)data, len) != (int)len) return false;
    m_appendCount++;
    // Periodic sync without close — bounds power-cut loss to ~30 records while
    // keeping the FAT directory entry honest for boot-time recovery.
    if ((m_appendCount % 30) == 0) m_outage.flush();
    return true;
}

bool RecordSpool::append(const char* data, uint16_t len)
{
    return writeRecord(0, 0, data, len);
}

bool RecordSpool::appendUnstamped(const char* data, uint16_t len, uint64_t tickUs)
{
    uint32_t bootId = timeBootId();
    uint8_t prefix[SPOOL_STAMP_PREFIX] = {
        SPOOL_MARK_UNSTAMPED,
        (uint8_t)(bootId >> 24), (uint8_t)(bootId >> 16), (uint8_t)(bootId >> 8), (uint8_t)bootId,
        (uint8_t)(tickUs >> 56), (uint8_t)(tickUs >> 48), (uint8_t)(tickUs >> 40), (uint8_t)(tickUs >> 32),
        (uint8_t)(tickUs >> 24), (uint8_t)(tickUs >> 16), (uint8_t)(tickUs >> 8),  (uint8_t)tickUs,
    };
    return writeRecord(prefix, sizeof(prefix), data, len);
}

void RecordSpool::endOutage()
{
    if (!m_outage) return;
    Serial.print("[SPOOL] outage end ");
    Serial.print(m_appendCount);
    Serial.println(" record(s)");
    m_outage.flush();
    m_outage.close();
    m_outageSeq = 0;
    m_appendCount = 0;
}

void RecordSpool::closeForStandby()
{
    if (m_outage) {
        m_outage.flush();
        m_outage.close();
        m_outageSeq = 0;
    }
    if (m_drain) closeDrain(m_drain.position());
    // Anything that needed rewinding was rewound by the caller just before.
    m_cpCount = 0;
}

void RecordSpool::saveDrainPos(uint32_t seq, uint32_t offset)
{
    char path[32];
    posPath(path, sizeof(path), seq);
    File f = SD.open(path, FILE_WRITE);   // "w": truncates
    if (!f) {
        Serial.print("[SPOOL] pos save fail: ");
        Serial.println(path);
        return;
    }
    uint8_t b[4] = { (uint8_t)(offset >> 24), (uint8_t)(offset >> 16), (uint8_t)(offset >> 8), (uint8_t)offset };
    f.write(b, 4);
    f.close();
}

uint32_t RecordSpool::loadDrainPos(uint32_t seq)
{
    char path[32];
    posPath(path, sizeof(path), seq);
    if (!SD.exists(path)) return 0;
    File f = SD.open(path, FILE_READ);
    if (!f) return 0;
    uint8_t b[4];
    uint32_t offset = 0;
    if (f.read(b, 4) == 4)
        offset = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
    f.close();
    return offset;
}

void RecordSpool::closeDrain(uint32_t offset)
{
    saveDrainPos(m_drainSeq, offset);
    m_drain.close();
    m_drainSeq = 0;
}

bool RecordSpool::isRetired(uint32_t seq)
{
    for (int i = 0; i < m_retiredCount; i++)
        if (m_retired[i].seq == seq) return true;
    return false;
}

int RecordSpool::findOldestSeq(uint32_t excludeSeq)
{
    File root = SD.open("/SPOOL");
    if (!root) return -1;
    int oldest = -1;
    File f;
    while ((f = root.openNextFile())) {
        bool isPkt;
        uint32_t n = spoolSeqOf(f.name(), isPkt);
        f.close();
        if (n == 0 || !isPkt) continue;
        if (n == excludeSeq || isRetired(n)) continue;
        if (oldest < 0 || (int)n < oldest) oldest = (int)n;
    }
    root.close();
    return oldest;
}

bool RecordSpool::hasFilesToDrain()
{
    if (m_drain) return true;
    return findOldestSeq(m_outageSeq) >= 0;
}

bool RecordSpool::openNextDrainFile()
{
    if (m_drain) return true;
    int seq = findOldestSeq(m_outageSeq);
    if (seq < 0) return false;
    char path[32];
    spoolPath(path, sizeof(path), (uint32_t)seq);
    m_drain = SD.open(path, FILE_READ);
    if (!m_drain) {
        Serial.print("[SPOOL] drain open fail: ");
        Serial.println(path);
        return false;
    }
    m_drainSeq = (uint32_t)seq;
    m_drainSent = 0;
    uint32_t size = m_drain.size();
    uint32_t pos = loadDrainPos(m_drainSeq);
    if (pos > size) pos = size;
    m_drain.seek(pos);
    Serial.print("[SPOOL] draining ");
    Serial.print(path);
    Serial.print(" from ");
    Serial.print((unsigned int)pos);
    Serial.print(" of ");
    Serial.print((unsigned int)size);
    Serial.println(" bytes");
    return true;
}

void RecordSpool::dropDrainFile(const char* reason)
{
    char path[32];
    spoolPath(path, sizeof(path), m_drainSeq);
    if (m_drain) m_drain.close();
    SD.remove(path);
    char pos[32];
    posPath(pos, sizeof(pos), m_drainSeq);
    SD.remove(pos);
    Serial.print("[SPOOL] ");
    Serial.print(reason);
    Serial.print(": ");
    Serial.println(path);
    m_drainSeq = 0;
}

// The open drain file reached its end. Keep it on the card, skipped by the
// drain, until its last send ages out of the resend window — a link loss
// inside that window may still need to rewind into it.
void RecordSpool::retireDrainFile()
{
    if (m_retiredCount == MAX_RETIRED) {
        // Out of slots: the oldest retiree (slot 0, they are appended in
        // order) loses its rewind cover early.
        char path[32];
        spoolPath(path, sizeof(path), m_retired[0].seq);
        SD.remove(path);
        posPath(path, sizeof(path), m_retired[0].seq);
        SD.remove(path);
        for (int i = 1; i < m_retiredCount; i++) m_retired[i - 1] = m_retired[i];
        m_retiredCount--;
    }
    uint32_t seq = m_drainSeq;
    closeDrain(m_drain.size());
    m_retired[m_retiredCount++] = { seq, millis() };
    Serial.print("[SPOOL] drained (held for resend window): /SPOOL/");
    Serial.print((unsigned int)seq);
    Serial.println(".PKT");
}

void RecordSpool::expireRetired(uint32_t windowMs)
{
    uint32_t now = millis();
    int w = 0;
    for (int i = 0; i < m_retiredCount; i++) {
        if (now - m_retired[i].ms >= windowMs) {
            char path[32];
            spoolPath(path, sizeof(path), m_retired[i].seq);
            SD.remove(path);
            posPath(path, sizeof(path), m_retired[i].seq);
            SD.remove(path);
            Serial.print("[SPOOL] drained+removed: /SPOOL/");
            Serial.print((unsigned int)m_retired[i].seq);
            Serial.println(".PKT");
        } else {
            m_retired[w++] = m_retired[i];
        }
    }
    m_retiredCount = w;
}

// Remember where in which file the drain was at this moment. One checkpoint
// per second per file is enough resolution for a minutes-long window.
void RecordSpool::checkpoint(uint32_t offset)
{
    uint32_t now = millis();
    if (m_cpCount) {
        const Checkpoint& last = m_cp[(m_cpHead + DRAIN_CHECKPOINTS - 1) % DRAIN_CHECKPOINTS];
        if (last.seq == m_drainSeq && now - last.ms < 1000) return;
    }
    m_cp[m_cpHead] = { now, m_drainSeq, offset };
    m_cpHead = (m_cpHead + 1) % DRAIN_CHECKPOINTS;
    if (m_cpCount < DRAIN_CHECKPOINTS) m_cpCount++;
}

int RecordSpool::rewindDrain(uint32_t windowMs)
{
    // The open handle's position goes to its sidecar first, so a file the
    // window does not reach still resumes where it was.
    if (m_drain) closeDrain(m_drain.position());

    const int MAX_FILES = 16;
    uint32_t seqs[MAX_FILES], offs[MAX_FILES];
    int files = 0;
    uint32_t now = millis();
    for (int i = 0; i < m_cpCount; i++) {
        const Checkpoint& c = m_cp[(m_cpHead + DRAIN_CHECKPOINTS - m_cpCount + i) % DRAIN_CHECKPOINTS];
        if (now - c.ms >= windowMs) continue;
        int k = 0;
        while (k < files && seqs[k] != c.seq) k++;
        if (k == files) {
            if (files == MAX_FILES) continue;
            seqs[files] = c.seq;
            offs[files] = c.offset;
            files++;
        } else if (c.offset < offs[k]) {
            offs[k] = c.offset;
        }
    }
    m_cpCount = 0;

    int rewound = 0;
    for (int k = 0; k < files; k++) {
        char path[32];
        spoolPath(path, sizeof(path), seqs[k]);
        if (!SD.exists(path)) continue;
        saveDrainPos(seqs[k], offs[k]);
        // A retired file becomes an ordinary drain candidate again.
        int w = 0;
        for (int i = 0; i < m_retiredCount; i++)
            if (m_retired[i].seq != seqs[k]) m_retired[w++] = m_retired[i];
        m_retiredCount = w;
        Serial.print("[SPOOL] rewind ");
        Serial.print(path);
        Serial.print(" to ");
        Serial.println((unsigned int)offs[k]);
        rewound++;
    }
    return rewound;
}

bool RecordSpool::drainOneRecord(TeleClientUDP& tc, CStorageRAM& store)
{
    expireRetired(RESEND_WINDOW_MS);

    // Until something has told this device the time, draining can only spend
    // records on server-arrival stamps — the exact defect the spool exists to
    // avoid. Wait; the anchor lands within seconds of the link coming up.
    if (!timeAnchorIsSet()) return false;

    if (!m_drain && !openNextDrainFile()) return false;

    // Reached end of file → retire it, look for the next file on the next call.
    if (m_drain.position() >= m_drain.size()) {
        retireDrainFile();
        return true;
    }

    uint32_t recordStart = m_drain.position();
    uint8_t hdr[2];
    if (m_drain.read(hdr, 2) != 2) {
        dropDrainFile("short header");
        return true;
    }
    uint16_t len = ((uint16_t)hdr[0] << 8) | hdr[1];
    if (len == 0 || len > SERIALIZE_BUFFER_SIZE + SPOOL_STAMP_PREFIX) {
        dropDrainFile("bad length");
        return true;
    }

    char buf[SERIALIZE_BUFFER_SIZE + SPOOL_STAMP_PREFIX];
    if ((uint16_t)m_drain.read((uint8_t*)buf, len) != len) {
        dropDrainFile("short payload");
        return true;
    }

    const char* out = buf;
    unsigned int outLen = len;

    if (len > SPOOL_STAMP_PREFIX && buf[0] == SPOOL_MARK_UNSTAMPED) {
        uint32_t bootId = ((uint32_t)(uint8_t)buf[1] << 24) | ((uint32_t)(uint8_t)buf[2] << 16)
                        | ((uint32_t)(uint8_t)buf[3] << 8)  |  (uint32_t)(uint8_t)buf[4];
        uint64_t tickUs = 0;
        for (int i = 5; i < SPOOL_STAMP_PREFIX; i++) tickUs = (tickUs << 8) | (uint8_t)buf[i];

        if (bootId != timeBootId()) {
            // The tick is measured from a previous boot's monotonic clock, which
            // nothing in this session can convert. Sending it anyway hands the
            // server an untimed packet — precisely the mis-dating this scheme
            // exists to prevent — so the record goes no further.
            Serial.println("[SPOOL] stale-boot record dropped");
            return true;
        }
        uint32_t utc;
        if (!timeAnchorResolve(tickUs, utc)) {
            // No anchor yet. Rewind and wait: these records are the whole reason
            // the drain exists, and there is no point spending them untimed.
            m_drain.seek(recordStart);
            return false;
        }
        store.purge();
        store.load(buf + SPOOL_STAMP_PREFIX, len - SPOOL_STAMP_PREFIX);
        store.untailer();
        timeWriteStamp(store, utc);
        store.tailer();
        out = store.buffer();
        outLen = store.length();
    }

    if (tc.transmit(out, outLen)) {
        store.purge();
        checkpoint(recordStart);
        if (++m_drainSent % DRAIN_POS_SAVE_EVERY == 0)
            saveDrainPos(m_drainSeq, m_drain.position());
        return true;
    }

    // Transmit failed — the cell is in a bad way, and a new outage spool file
    // will open the moment live transmits start failing too. Close the read
    // handle with this record as the resume point.
    closeDrain(recordStart);
    store.purge();
    return false;
}

/*******************************************************************************
  SentRing — the last few minutes of live sends, for re-spooling on link loss.
*******************************************************************************/

void SentRing::evictOldest()
{
    m_oldest = (m_oldest + 1) % SENT_RING_ENTRIES;
    m_count--;
}

void SentRing::push(const char* data, uint16_t len, bool stamped, uint64_t tickUs)
{
    if (len == 0 || len > SENT_RING_BYTES / 4) return;
    if (m_count == SENT_RING_ENTRIES) evictOldest();

    // Entries are written contiguously, so everything at or after m_writePos
    // is older than everything before it. Wrapping evicts that older tail
    // first; then whatever the new bytes would overlap goes, oldest first.
    uint32_t start = m_writePos;
    if (start + len > SENT_RING_BYTES) {
        while (m_count && m_entry[m_oldest].offset >= start) evictOldest();
        start = 0;
    }
    while (m_count && m_entry[m_oldest].offset >= start && m_entry[m_oldest].offset < start + len)
        evictOldest();

    memcpy(m_data + start, data, len);
    m_entry[(m_oldest + m_count) % SENT_RING_ENTRIES] = { start, len, stamped, (uint32_t)millis(), tickUs };
    m_count++;
    m_writePos = start + len;
}

int SentRing::respool(RecordSpool& spool, uint32_t windowMs)
{
    uint32_t now = millis();
    int n = 0;
    for (int i = 0; i < m_count; i++) {
        const Entry& e = m_entry[(m_oldest + i) % SENT_RING_ENTRIES];
        if (now - e.ms >= windowMs) continue;
        if (e.stamped)
            spool.append(m_data + e.offset, e.len);
        else
            spool.appendUnstamped(m_data + e.offset, e.len, e.tick);
        n++;
    }
    m_oldest = 0;
    m_count = 0;
    m_writePos = 0;
    return n;
}
