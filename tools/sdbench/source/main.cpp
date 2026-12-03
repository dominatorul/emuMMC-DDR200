// SDBench: SD card benchmark for Horizon OS.
//
// Accuracy rules:
// - Reads and writes go straight to fsFileRead/fsFileWrite. No stdio, no
//   newlib buffering, no fsdev path translation inside the timed loop.
// - Buffers are page aligned, so FS maps them directly.
// - Timing uses the 19.2 MHz system tick and covers only the transfers
//   (plus the flush for writes). Opening and closing files are not timed.
// - Each sequential test runs three times, and the median is reported.
// - The fixture holds a unique, position-dependent pattern. A separate
//   untimed pass and every random read verify the data, so a fast but
//   corrupting link shows up as errors instead of a good score.
// - MB/s is decimal (10^6), the unit card vendors use. MiB/s is also shown.

#include <switch.h>
#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#define VERSION "1.2.1"
#define BENCH_DIR "/bench"
#define FIXTURE_PATH "/bench/fixture_v2.bin"
#define WRITE_PATH "/bench/write_test.bin"
#define OLD_FIXTURE_PATH "/bench/read_fixture.bin"
#define LOG_PATH "sdmc:/bench/sdbench.log"

constexpr u64 KiB = 1024, MiB = 1024 * KiB;
constexpr u64 FixtureSize = 512 * MiB;
constexpr u64 MaxChunk = 8 * MiB;
constexpr int SeqRuns = 3;
constexpr int SustainedRuns = 4;
constexpr s64 InputIntervalNs = 16'000'000;
constexpr s64 SettleNs = 250'000'000;

static std::atomic<bool> stop_requested{false};
static PadState pad;
static bool input_thread_running;
static char log_text[32768];
static size_t log_size;
static FsFileSystem *sd;
static u8 *buffer;
static u64 verify_errors, verify_bytes;

static void PollInput() {
    padUpdate(&pad);
    if (padGetButtons(&pad) & HidNpadButton_Plus)
        stop_requested.store(true, std::memory_order_relaxed);
}

static void WatchInput(void *) {
    while (!stop_requested.load(std::memory_order_relaxed)) {
        PollInput();
        svcSleepThread(InputIntervalNs);
    }
}

static bool Stopped() {
    if (!input_thread_running)
        PollInput();
    return stop_requested.load(std::memory_order_relaxed);
}

__attribute__((format(printf, 1, 2)))
static void Print(const char *format, ...) {
    va_list args, copy;
    va_start(args, format);
    va_copy(copy, args);
    vprintf(format, args);
    va_end(args);
    size_t available = sizeof(log_text) - log_size;
    int written = vsnprintf(log_text + log_size, available, format, copy);
    va_end(copy);
    if (written > 0)
        log_size += std::min(static_cast<size_t>(written), available - 1);
    consoleUpdate(NULL);
}

static bool SaveLog() {
    FILE *file = fopen(LOG_PATH, "ab");
    if (!file)
        return false;
    bool saved = fwrite(log_text, 1, log_size, file) == log_size && fflush(file) == 0;
    return fclose(file) == 0 && saved;
}

static double Seconds(u64 ticks) {
    return (double)ticks / (double)armGetSystemTickFreq();
}

static void SizeLabel(char *out, size_t n, u64 bytes) {
    if (bytes >= MiB)
        snprintf(out, n, "%llu MiB", (unsigned long long)(bytes / MiB));
    else
        snprintf(out, n, "%llu KiB", (unsigned long long)(bytes / KiB));
}

// Every 8-byte word depends on its file offset, so misplaced, stale or
// shifted data all fail the check.
static inline u64 PatternWord(u64 offset) {
    u64 x = offset ^ 0x5DB2C0DE5DB2C0DEull;
    x ^= x >> 33;
    x *= 0xFF51AFD7ED558CCDull;
    x ^= x >> 33;
    x *= 0xC4CEB9FE1A85EC53ull;
    return x ^ (x >> 33);
}

static void FillPattern(u8 *buf, u64 offset, u64 size) {
    u64 *w = reinterpret_cast<u64 *>(buf);
    for (u64 i = 0; i < size / 8; ++i)
        w[i] = PatternWord(offset + i * 8);
}

static u64 CheckPattern(const u8 *buf, u64 offset, u64 size) {
    const u64 *w = reinterpret_cast<const u64 *>(buf);
    u64 bad = 0;
    for (u64 i = 0; i < size / 8; ++i) {
        if (w[i] != PatternWord(offset + i * 8)) {
            if (verify_errors + bad == 0)
                Print("\n  first data mismatch at byte %llu\n", (unsigned long long)(offset + i * 8));
            ++bad;
        }
    }
    verify_bytes += size;
    verify_errors += bad;
    return bad;
}

static void PrintFsError(const char *what, Result rc) {
    Print("\n%s failed: 0x%08X (module %u, description %u)\n", what, rc, R_MODULE(rc), R_DESCRIPTION(rc));
}

static bool OpenFile(const char *path, u32 mode, FsFile *file) {
    char p[FS_MAX_PATH];
    snprintf(p, sizeof(p), "%s", path);
    Result rc = fsFsOpenFile(sd, p, mode, file);
    if (R_FAILED(rc)) {
        PrintFsError("open", rc);
        return false;
    }
    return true;
}

static void Settle() {
    svcSleepThread(SettleNs);
}

// Sequential read of `total` bytes in `chunk` pieces. Returns MB/s or -1.
static double ReadRun(u64 chunk, u64 total) {
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Read, &file))
        return -1.0;
    Settle();
    u64 start = armGetSystemTick();
    for (u64 off = 0; off < total; off += chunk) {
        if (Stopped()) {
            fsFileClose(&file);
            return -1.0;
        }
        u64 got = 0;
        Result rc = fsFileRead(&file, off, buffer, chunk, FsReadOption_None, &got);
        if (R_FAILED(rc) || got != chunk) {
            PrintFsError("read", rc);
            fsFileClose(&file);
            return -1.0;
        }
    }
    u64 ticks = armGetSystemTick() - start;
    fsFileClose(&file);
    return (double)total / 1e6 / Seconds(ticks);
}

static bool FixtureValid() {
    FsFile file;
    char p[FS_MAX_PATH] = FIXTURE_PATH;
    if (R_FAILED(fsFsOpenFile(sd, p, FsOpenMode_Read, &file)))
        return false;
    s64 size = 0;
    bool ok = R_SUCCEEDED(fsFileGetSize(&file, &size)) && (u64)size == FixtureSize;
    const u64 probes[] = {0, FixtureSize / 2, FixtureSize - MiB};
    for (u64 off : probes) {
        u64 got = 0;
        if (!ok || R_FAILED(fsFileRead(&file, off, buffer, MiB, FsReadOption_None, &got)) || got != MiB) {
            ok = false;
            break;
        }
        const u64 *w = reinterpret_cast<const u64 *>(buffer);
        for (u64 i = 0; i < MiB / 8 && ok; i += 4096)
            ok = w[i] == PatternWord(off + i * 8);
    }
    fsFileClose(&file);
    return ok;
}

// Test files from this and older versions. Removed before each run, so a
// stopped or crashed run never leaves stale data behind, and again at
// the end.
static void RemoveTestFiles() {
    const char *paths[] = {FIXTURE_PATH, WRITE_PATH, OLD_FIXTURE_PATH,
                           "/bench/read_fixture.tmp", "/bench/temporary.bin"};
    char p[FS_MAX_PATH];
    for (const char *path : paths) {
        snprintf(p, sizeof(p), "%s", path);
        fsFsDeleteFile(sd, p);
    }
    for (int i = 0; i < 16; ++i) {
        snprintf(p, sizeof(p), "/bench/soak_%02d.bin", i);
        fsFsDeleteFile(sd, p);
    }
}

// The test file is written fresh every run, so each run starts from the
// same state and never reads a file left by another version.
static bool PrepareFixture() {
    RemoveTestFiles();
    Print("Writing a fresh %llu MiB test file...\n", (unsigned long long)(FixtureSize / MiB));
    char p[FS_MAX_PATH] = FIXTURE_PATH;
    Result rc = fsFsCreateFile(sd, p, FixtureSize, 0);
    if (R_FAILED(rc)) {
        PrintFsError("create test file", rc);
        return false;
    }
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Write, &file))
        return false;
    for (u64 off = 0; off < FixtureSize; off += MaxChunk) {
        if (Stopped()) {
            fsFileClose(&file);
            fsFsDeleteFile(sd, p);
            return false;
        }
        FillPattern(buffer, off, MaxChunk);
        rc = fsFileWrite(&file, off, buffer, MaxChunk, FsWriteOption_None);
        if (R_FAILED(rc)) {
            PrintFsError("write test file", rc);
            fsFileClose(&file);
            fsFsDeleteFile(sd, p);
            return false;
        }
    }
    rc = fsFileFlush(&file);
    fsFileClose(&file);
    if (R_FAILED(rc)) {
        PrintFsError("flush test file", rc);
        return false;
    }
    fsFsCommit(sd);
    if (!FixtureValid()) {
        Print("The test file did not read back correctly\n");
        return false;
    }
    return true;
}

static void PrintRate(const char *kind, u64 chunk, double mbs, double lo, double hi) {
    char label[24];
    SizeLabel(label, sizeof(label), chunk);
    Print("%-10s %-8s %7.2f MB/s %7.2f MiB/s", kind, label, mbs, mbs * 1e6 / MiB);
    if (lo >= 0.0)
        Print("   (%.1f - %.1f)", lo, hi);
    Print("\n");
}

static void SequentialReads() {
    Print("Sequential read, median of %d runs, MB/s range in brackets\n", SeqRuns);
    const u64 chunks[] = {8 * MiB, 4 * MiB, 2 * MiB, 1 * MiB, 512 * KiB, 256 * KiB,
                          128 * KiB, 64 * KiB, 16 * KiB, 4 * KiB};
    for (u64 chunk : chunks) {
        // Large blocks read the whole file, small blocks stop sooner so
        // the 4 KiB test does not take minutes.
        u64 total = std::min(FixtureSize, chunk * 16384);
        double r[SeqRuns];
        for (int i = 0; i < SeqRuns; ++i) {
            r[i] = ReadRun(chunk, total);
            if (r[i] < 0.0)
                return;
        }
        std::sort(r, r + SeqRuns);
        PrintRate("Seq read", chunk, r[SeqRuns / 2], r[0], r[SeqRuns - 1]);
    }
    Print("\n");
}

static void SustainedRead() {
    Print("Sustained read, %d x %llu MiB at 1 MiB blocks:\n ", SustainedRuns,
          (unsigned long long)(FixtureSize / MiB));
    double lo = 1e9, hi = 0.0;
    int done = 0;
    for (int i = 0; i < SustainedRuns; ++i) {
        double r = ReadRun(MiB, FixtureSize);
        if (r < 0.0)
            break;
        lo = std::min(lo, r);
        hi = std::max(hi, r);
        ++done;
        Print(" %.1f", r);
    }
    if (done)
        Print("\n  min %.1f  max %.1f MB/s, drop %.1f%%\n", lo, hi, 100.0 - lo * 100.0 / hi);
    Print("\n");
}

// Queue-depth-1 random reads at aligned offsets. Only the read calls are
// timed; each result is verified between reads.
static void RandomReads() {
    Print("Random read, queue depth 1, data verified\n");
    struct { u64 chunk, ops; } tests[] = {{4 * KiB, 4096}, {64 * KiB, 2048}, {512 * KiB, 512}};
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Read, &file))
        return;
    u64 rng = 0x2545F4914F6CDD1Dull;
    for (auto &t : tests) {
        Settle();
        u64 slots = FixtureSize / t.chunk, ticks = 0, done = 0, bad = 0;
        for (; done < t.ops && !Stopped(); ++done) {
            rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17;
            u64 off = (rng % slots) * t.chunk, got = 0;
            u64 start = armGetSystemTick();
            Result rc = fsFileRead(&file, off, buffer, t.chunk, FsReadOption_None, &got);
            ticks += armGetSystemTick() - start;
            if (R_FAILED(rc) || got != t.chunk) {
                PrintFsError("random read", rc);
                fsFileClose(&file);
                return;
            }
            bad += CheckPattern(buffer, off, t.chunk) != 0;
        }
        if (done < t.ops)
            break;
        double sec = Seconds(ticks);
        char label[24];
        SizeLabel(label, sizeof(label), t.chunk);
        Print("Rand read  %-8s %7.2f MB/s %8.0f IOPS  %6.3f ms avg%s\n", label,
              (double)(t.chunk * done) / 1e6 / sec, done / sec, sec * 1e3 / done,
              bad ? "  DATA ERRORS" : "");
    }
    fsFileClose(&file);
    Print("\n");
}

static void VerifyFixture() {
    Print("Verifying all %llu MiB of the test file... ", (unsigned long long)(FixtureSize / MiB));
    FsFile file;
    if (!OpenFile(FIXTURE_PATH, FsOpenMode_Read, &file))
        return;
    u64 before = verify_errors;
    for (u64 off = 0; off < FixtureSize; off += MaxChunk) {
        u64 got = 0;
        if (Stopped()) {
            fsFileClose(&file);
            return;
        }
        Result rc = fsFileRead(&file, off, buffer, MaxChunk, FsReadOption_None, &got);
        if (R_FAILED(rc) || got != MaxChunk) {
            PrintFsError("verify read", rc);
            fsFileClose(&file);
            return;
        }
        CheckPattern(buffer, off, MaxChunk);
    }
    fsFileClose(&file);
    u64 bad = verify_errors - before;
    if (bad)
        Print("%llu bad words\n\n", (unsigned long long)bad);
    else
        Print("OK\n\n");
}

// Writes a new file from empty, as a game install or copy would, and
// includes the final flush. The 8 MiB file is read back and verified.
static void SequentialWrites() {
    Print("Sequential write to a new file, flush included\n");
    const u64 chunks[] = {8 * MiB, 1 * MiB, 512 * KiB, 64 * KiB, 4 * KiB};
    char p[FS_MAX_PATH] = WRITE_PATH;
    for (u64 chunk : chunks) {
        u64 total = std::min(256 * MiB, chunk * 4096);
        fsFsDeleteFile(sd, p);
        Result rc = fsFsCreateFile(sd, p, 0, 0);
        FsFile file;
        if (R_FAILED(rc)) {
            PrintFsError("create write file", rc);
            return;
        }
        if (!OpenFile(WRITE_PATH, FsOpenMode_Write | FsOpenMode_Append, &file))
            return;
        Settle();
        // Writes are synchronous, so pattern generation is kept off the
        // clock by timing each write call and the flush.
        u64 ticks = 0;
        for (u64 off = 0; off < total && R_SUCCEEDED(rc); off += chunk) {
            if (Stopped()) {
                fsFileClose(&file);
                fsFsDeleteFile(sd, p);
                return;
            }
            if (off % MaxChunk == 0)
                FillPattern(buffer, off, MaxChunk);
            u64 start = armGetSystemTick();
            rc = fsFileWrite(&file, off, buffer + off % MaxChunk, chunk, FsWriteOption_None);
            ticks += armGetSystemTick() - start;
        }
        if (R_SUCCEEDED(rc)) {
            u64 start = armGetSystemTick();
            rc = fsFileFlush(&file);
            ticks += armGetSystemTick() - start;
        }
        fsFileClose(&file);
        if (R_FAILED(rc)) {
            PrintFsError("write", rc);
            fsFsDeleteFile(sd, p);
            return;
        }
        PrintRate("Seq write", chunk, (double)total / 1e6 / Seconds(ticks), -1.0, -1.0);

        if (chunk == MaxChunk && OpenFile(WRITE_PATH, FsOpenMode_Read, &file)) {
            u64 bad = 0;
            for (u64 off = 0; off < total; off += MaxChunk) {
                u64 got = 0;
                rc = fsFileRead(&file, off, buffer, MaxChunk, FsReadOption_None, &got);
                if (R_FAILED(rc) || got != MaxChunk) {
                    PrintFsError("write readback", rc);
                    break;
                }
                bad += CheckPattern(buffer, off, MaxChunk);
            }
            fsFileClose(&file);
            Print("  written data read back: %s\n", bad ? "MISMATCH" : "OK");
        }
    }
    fsFsDeleteFile(sd, p);
    Print("\n");
}

// Rewrites part of the existing test file with the same pattern, so no
// clusters are allocated. This is closer to an install, which creates its
// file at full size first. The file keeps its contents.
static void OverwriteInPlace() {
    Print("Sequential overwrite of the existing test file, flush included\n");
    const u64 chunks[] = {8 * MiB, 1 * MiB, 512 * KiB, 64 * KiB, 4 * KiB};
    for (u64 chunk : chunks) {
        u64 total = std::min(256 * MiB, chunk * 4096);
        FsFile file;
        if (!OpenFile(FIXTURE_PATH, FsOpenMode_Write, &file))
            return;
        Settle();
        Result rc = 0;
        u64 ticks = 0;
        for (u64 off = 0; off < total && R_SUCCEEDED(rc); off += chunk) {
            if (Stopped()) {
                fsFileClose(&file);
                return;
            }
            if (off % MaxChunk == 0)
                FillPattern(buffer, off, MaxChunk);
            u64 start = armGetSystemTick();
            rc = fsFileWrite(&file, off, buffer + off % MaxChunk, chunk, FsWriteOption_None);
            ticks += armGetSystemTick() - start;
        }
        if (R_SUCCEEDED(rc)) {
            u64 start = armGetSystemTick();
            rc = fsFileFlush(&file);
            ticks += armGetSystemTick() - start;
        }
        fsFileClose(&file);
        if (R_FAILED(rc)) {
            PrintFsError("overwrite", rc);
            return;
        }
        PrintRate("Overwrite", chunk, (double)total / 1e6 / Seconds(ticks), -1.0, -1.0);
    }
    Print("\n");
}

static void PrintHeader() {
    time_t now = time(NULL);
    struct tm *t = localtime(&now);
    char date[32] = "unknown time";
    if (t)
        strftime(date, sizeof(date), "%Y-%m-%d %H:%M:%S", t);
    u32 v = hosversionGet();
    Print("=== SDBench " VERSION " | %s | HOS %u.%u.%u ===\n", date,
          HOSVER_MAJOR(v), HOSVER_MINOR(v), HOSVER_MICRO(v));

    FsDeviceOperator op;
    if (R_SUCCEEDED(fsOpenDeviceOperator(&op))) {
        s64 user = 0, mode = -1;
        u8 cid[16] = {};
        fsDeviceOperatorGetSdCardUserAreaSize(&op, &user);
        fsDeviceOperatorGetSdCardSpeedMode(&op, &mode);
        bool have_cid = R_SUCCEEDED(fsDeviceOperatorGetSdCardCid(&op, cid, sizeof(cid), sizeof(cid)));
        Print("SD %.1f GB, FS speed mode %lld, CID ", user / 1e9, (long long)mode);
        for (int i = 0; have_cid && i < 16; ++i)
            Print("%02X", cid[i]);
        Print("\n");
        fsDeviceOperatorClose(&op);
    }
    s64 free_space = 0;
    char root[FS_MAX_PATH] = "/";
    fsFsGetFreeSpace(sd, root, &free_space);
    Print("Free %.1f GB. MB/s = 10^6 bytes/s.\n\n", free_space / 1e9);
}

static void RunBenchmarks() {
    char dir[FS_MAX_PATH] = BENCH_DIR;
    fsFsCreateDirectory(sd, dir);
    PrintHeader();
    if (!PrepareFixture()) {
        if (!Stopped())
            Print("Could not prepare the test file\n\n");
        return;
    }
    SequentialReads();
    if (!Stopped()) SustainedRead();
    if (!Stopped()) RandomReads();
    if (!Stopped()) VerifyFixture();
    if (!Stopped()) SequentialWrites();
    if (!Stopped()) OverwriteInPlace();
    if (!Stopped()) VerifyFixture();
    if (verify_bytes)
        Print("Data check: %.1f MiB verified, %llu bad words%s\n", verify_bytes / (double)MiB,
              (unsigned long long)verify_errors, verify_errors ? "  <-- CORRUPTION" : "");
}

int main() {
    consoleInit(NULL);
    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    padInitializeDefault(&pad);
    Thread input_thread;
    if (R_SUCCEEDED(threadCreate(&input_thread, WatchInput, nullptr, nullptr, 0x4000, 0x30, -2))) {
        input_thread_running = R_SUCCEEDED(threadStart(&input_thread));
        if (!input_thread_running)
            threadClose(&input_thread);
    }
    printf("Press + to stop, save the log and exit.\n\n");
    consoleUpdate(NULL);

    sd = fsdevGetDeviceFileSystem("sdmc");
    buffer = static_cast<u8 *>(aligned_alloc(0x1000, MaxChunk));
    if (!sd || !buffer)
        Print("No SD file system or no memory for the %llu MiB buffer\n", (unsigned long long)(MaxChunk / MiB));
    else {
        RunBenchmarks();
        RemoveTestFiles();
    }

    bool stopped = Stopped();
    Print(stopped ? "Stopped with +.\n\n" : "Done.\n\n");
    printf(SaveLog() ? "Log saved to /bench/sdbench.log\n" : "Could not save /bench/sdbench.log\n");
    if (!stopped)
        printf("Press + to exit.\n");
    consoleUpdate(NULL);

    while (!Stopped() && appletMainLoop())
        svcSleepThread(InputIntervalNs);
    stop_requested.store(true, std::memory_order_relaxed);
    if (input_thread_running) {
        threadWaitForExit(&input_thread);
        threadClose(&input_thread);
    }
    free(buffer);
    consoleExit(NULL);
    return 0;
}
