#include "np3d_rom.h"
#ifdef NP3D_VIRTUAL_FAT
#ifdef B4DS
#pragma GCC optimize("Oz")
#else
#pragma GCC optimize("Os")
#endif
#include "np3d_fat.h"
#include "np3d_rom.h"
#include "np3d_trace.h"
#include "tonccpy.h"
#include "nocashMessage.h"
#include <nds/card.h>
#include <nds/interrupts.h>
#include <nds/memory.h>
#include <nds/ipc.h>
#include <nds/bios.h>
#ifdef NP3D_ASYNC_IO
#include "card.h"
#endif
#if defined(B4DS) && defined(ARM9)
extern vu32* volatile sharedAddr;
#endif

#ifdef BUILDFATTABLE
static Np3dFatState bootState;
#endif
static Np3dFatState* state;
#if !defined(B4DS) || defined(BUILDFATTABLE)
static u32 descriptorCluster;
#endif
#ifndef B4DS
static Np3dRead request;
static aFile* requestFile;
#endif
#ifdef NP3D_ASYNC_IO
static Np3dLookup lookup;
static struct {
    aFile* file;
    u8* output;
    u32 offset, length, take, skip;
    u8 active;
    bool map, mapReady;
} transfer;
static bool synchronousRead;
static u32 fileIOLock;
static bool resumeTransfer(bool start);
static bool readMapAsync(void* context, u32 kind, u32 offset, void* output, u32 length);
#endif
#if NP3D_LAUNCH_TRACE && defined(BUILDFATTABLE)
extern u32 np3dTraceCluster;
static u32 tracedSources;
static u32 readCount;
#endif
#if NP3D_LAUNCH_TRACE && defined(ARM7)
static u32 physicalReadCount;
#endif
#if NP3D_LAUNCH_TRACE && (!defined(B4DS) || defined(BUILDFATTABLE))
#ifdef BUILDFATTABLE
#define TRACE_CLUSTER np3dTraceCluster
#else
#define TRACE_CLUSTER (state ? state->traceCluster : 0)
#endif
#endif

static void readFailure(const char* message, u32 a, u32 b, u32 c) __attribute__((noreturn));
static void readFailure(const char* message, u32 a, u32 b, u32 c)
{
#if NP3D_LAUNCH_TRACE && (!defined(B4DS) || defined(BUILDFATTABLE))
#ifdef BUILDFATTABLE
    np3dTraceFailure(np3dTraceCluster, message, a, b, c);
#else
    np3dTraceFailure(state ? state->traceCluster : 0, message, a, b, c);
#endif
#else
    nocashMessage(message);
    while (1);
#endif
}

static void readCardBlock(Np3dFatState* state, u32 offset)
{
#if defined(B4DS) && defined(ARM9)
    vu32* request = sharedAddr + 3;
    while (1) {
        *request = 0;
        IPC_SendSync(8);
        while (!*request);
        sysSetCardOwner(BUS_OWNER_ARM9);
        u16 spi = REG_AUXSPICNT;
        if (!(spi & CARD_SPI_BUSY)
            && (spi & (CARD_SPI_ENABLE | CARD_SPI_HOLD)) != (CARD_SPI_ENABLE | CARD_SPI_HOLD)) break;
        sysSetCardOwner(BUS_OWNER_ARM7);
        *request = 0;
        swiDelay(64);
    }
#endif
    u32 control = state->rom.launch.cardControl & ~CARD_BLK_SIZE(7);
    vu8* command = (vu8*)0x040001a8;
#if NP3D_LAUNCH_TRACE
    u32 polls = 0;
#endif
    while (REG_ROMCTRL & CARD_BUSY) {
#if NP3D_LAUNCH_TRACE
        if (++polls == 0x1000000) readFailure("ERROR card busy before B7", offset, REG_ROMCTRL, REG_AUXSPICNT);
#endif
    }
    u16 previous = REG_AUXSPICNT;
#if NP3D_LAUNCH_TRACE && defined(ARM7)
    ++physicalReadCount;
    bool trace = physicalReadCount <= 16 || !(physicalReadCount & (physicalReadCount - 1));
    if (trace) {
        np3dTraceEvent("B7 begin (a=number b=offset c=EXMEM)", physicalReadCount, offset, REG_EXMEMSTAT);
        np3dTraceEvent("B7 registers before (a=ROMCTRL b=SPI c=IPC)", REG_ROMCTRL, previous, REG_IPC_SYNC);
    }
#endif
    REG_AUXSPICNT = CARD_CR1_ENABLE << 8;
    command[0] = CARD_CMD_DATA_READ;
    command[1] = offset >> 24;
    command[2] = offset >> 16;
    command[3] = offset >> 8;
    command[4] = offset;
    command[5] = command[6] = command[7] = 0;
#if NP3D_LAUNCH_TRACE && defined(ARM7)
    if (trace) np3dTraceEvent("B7 command (a=command b=offset c=control)", CARD_CMD_DATA_READ, offset, control);
#endif
    REG_ROMCTRL = control | CARD_ACTIVATE | CARD_nRESET | CARD_BLK_SIZE(1);
    u32 count = 0;
#if NP3D_LAUNCH_TRACE
    polls = 0;
#endif
    do {
#if NP3D_LAUNCH_TRACE
        if (++polls == 0x1000000) readFailure("ERROR card B7 transfer timeout", offset, REG_ROMCTRL, count);
#endif
        if (REG_ROMCTRL & CARD_DATA_READY) {
            u32 value = REG_CARD_DATA_RD;
            if (count < 128) state->cardBuffer[count++] = value;
        }
    } while (REG_ROMCTRL & CARD_BUSY);
    REG_AUXSPICNT = previous;
#if defined(ARM9)
    sysSetCardOwner(BUS_OWNER_ARM7);
    REG_IPC_SYNC &= ~0x0f00;
    *request = 0;
#endif
    if (count != 128) {
        readFailure("ERROR incomplete physical Game Card read", offset, count, REG_ROMCTRL);
    }
#if NP3D_LAUNCH_TRACE && defined(ARM7)
    if (physicalReadCount <= 4096 || trace) np3dTraceEvent("B7 data (a=offset b=word0 c=word127)", offset, state->cardBuffer[0], state->cardBuffer[127]);
#endif
}

#ifndef NP3D_ASYNC_IO
static bool readSource(void* context, u32 kind, u32 offset, void* output, u32 length)
{
#if defined(B4DS) && defined(ARM9)
    Np3dFatState* state = context;
#else
    (void)context;
#endif
#if NP3D_LAUNCH_TRACE && defined(BUILDFATTABLE)
    bool trace = !(tracedSources & BIT(kind));
    if (trace) {
        tracedSources |= BIT(kind);
        np3dTraceEvent("source read begin (a=kind b=offset c=length)", kind, offset, length);
        np3dTraceEvent("card registers before first source read", REG_ROMCTRL, REG_AUXSPICNT, REG_EXMEMSTAT);
    }
#endif
    if (kind) {
        u32 received = fileRead(output, kind == 1 ? &state->patchFile : &state->mapFile, offset, length);
        np3dTraceCheckSd(TRACE_CLUSTER);
        if (received != length) readFailure("ERROR SD read", kind, offset, received);
#if NP3D_LAUNCH_TRACE && defined(BUILDFATTABLE)
        if (trace) np3dTraceEvent("source SD read complete", kind, offset, received);
#endif
        return true;
    }
    u8* destination = output;
    while (length) {
        u32 take;
        if (offset < 0x8000 || (state->rom.launch.prefixCluster & NP3D_SOURCE_FILE)) {
            take = (state->rom.launch.prefixCluster & NP3D_SOURCE_FILE) ? length : 0x8000 - offset;
            if (take > length) take = length;
            u32 received = fileRead((char*)destination, &state->prefixFile, offset, take);
            np3dTraceCheckSd(TRACE_CLUSTER);
            if (received != take) readFailure("ERROR SD read", offset, take, received);
#ifndef B4DS
        } else if (state->rom.launch.twlSize && offset >= state->rom.launch.twlStart
            && offset - state->rom.launch.twlStart < state->rom.launch.twlSize) {
            take = state->rom.launch.twlSize - (offset - state->rom.launch.twlStart);
            if (take > length) take = length;
            u32 received = fileRead((char*)destination, &state->prefixFile, 0x8000 + offset - state->rom.launch.twlStart, take);
            np3dTraceCheckSd(TRACE_CLUSTER);
            if (received != take) readFailure("ERROR SD TWL region read", offset, take, received);
#endif
        } else {
            take = 512 - (offset & 511);
            if (take > length) take = length;
            if (state->cardOffset != (offset & ~511u)) {
#ifdef BUILDFATTABLE
                if (state->cardOffset == UINT32_MAX) np3dTraceEvent("first physical B7 read begin", offset & ~511u, state->rom.launch.cardControl, REG_EXMEMSTAT);
#endif
                readCardBlock(state, offset & ~511u);
#ifdef BUILDFATTABLE
                if (state->cardOffset == UINT32_MAX) np3dTraceEvent("first physical B7 read complete", offset & ~511u, REG_ROMCTRL, REG_AUXSPICNT);
#endif
                state->cardOffset = offset & ~511u;
            }
            tonccpy(destination, (u8*)state->cardBuffer + (offset & 511), take);
        }
        offset += take;
        destination += take;
        length -= take;
    }
#if NP3D_LAUNCH_TRACE && defined(BUILDFATTABLE)
    if (trace) np3dTraceEvent("source card/prefix read complete", kind, state->cardOffset, 0);
#endif
    return true;
}
#endif

static void initialize(aFile* file)
{
#if defined(B4DS) && defined(ARM9)
    if (state) return;
#else
    if (descriptorCluster == file->firstCluster) return;
#endif
#ifdef BUILDFATTABLE
    state = &bootState;
    aFile descriptor = *file;
    descriptor.fatTableSettings &= ~fatVirtual;
    Np3dLaunch* launch = &state->rom.launch;
    np3dTraceEvent("descriptor read begin", file->firstCluster, sizeof(*launch), file->fatTableSettings);
    u32 received = fileRead((char*)launch, &descriptor, 0, sizeof(*launch));
    np3dTraceCheckSd(TRACE_CLUSTER);
    if (received != sizeof(*launch)) readFailure("ERROR descriptor SD read", file->firstCluster, sizeof(*launch), received);
#ifdef B4DS
    received = fileRead(state->returnPath, &descriptor, offsetof(Np3dLaunchFile, returnPath), sizeof(state->returnPath));
    if (received != sizeof(state->returnPath)) readFailure("ERROR return path SD read", file->firstCluster, sizeof(state->returnPath), received);
#endif
    np3dTraceEvent("descriptor read complete", launch->magic, launch->version, launch->mapSize);
    np3dTraceEvent("descriptor source clusters", launch->mapCluster, launch->dataCluster, launch->prefixCluster);
#ifdef TWOCARD
    getFileFromCluster(&state->mapFile, launch->mapCluster, false);
    getFileFromCluster(&state->patchFile, launch->dataCluster, false);
    getFileFromCluster(&state->prefixFile, launch->prefixCluster & ~NP3D_SOURCE_FILE, false);
#else
    getFileFromCluster(&state->mapFile, launch->mapCluster);
    getFileFromCluster(&state->patchFile, launch->dataCluster);
    getFileFromCluster(&state->prefixFile, launch->prefixCluster & ~NP3D_SOURCE_FILE);
#endif
    if (!np3dRomInit(&state->rom, launch, readSource, NULL)) readFailure("ERROR virtual map initialization", launch->magic, launch->version, launch->mapSize);
#if NP3D_LAUNCH_TRACE
    state->traceCluster = np3dTraceCluster;
#endif
    np3dTraceEvent("virtual map initialized", state->rom.count, launch->romSize, launch->cardControl);
#else
    state = (Np3dFatState*)file->fatTableCache;
    if (!state || state->rom.launch.magic != NP3D_LAUNCH_MAGIC || state->rom.launch.version != NP3D_LAUNCH_VERSION)
        readFailure("ERROR runtime virtual ROM state", (u32)state, file->firstCluster, file->fatTableCacheSize);
#ifdef NP3D_ASYNC_IO
    aFile* files[] = {&state->mapFile, &state->patchFile, &state->prefixFile};
    for (u32 i = 0; i < 3; ++i) {
        if (files[i]->fatTableSettings & fatCached)
            files[i]->fatTableCache = (u32*)((u32)state + (u32)files[i]->fatTableCache);
    }
    state->rom.read = readMapAsync;
#else
    state->rom.read = readSource;
#endif
#if defined(B4DS) && defined(ARM9)
    state->rom.context = state;
#else
    state->rom.context = NULL;
#endif
#if NP3D_LAUNCH_TRACE && defined(ARM7) && !defined(B4DS)
    np3dTraceBegin(state->traceCluster);
    np3dTraceEvent("runtime virtual ROM initialized", state->rom.count, state->rom.launch.cardControl, REG_EXMEMSTAT);
#endif
#endif
#if !defined(B4DS) || defined(BUILDFATTABLE)
    state->cardOffset = UINT32_MAX;
    descriptorCluster = file->firstCluster;
#endif
    return;
}

u32 np3dFileRead(char* output, aFile* file, u32 offset, u32 length)
{
#ifdef NP3D_ASYNC_IO
    int interrupts = enterCriticalSection();
    if (np3dFileReadPending())
        readFailure("ERROR overlapping virtual ROM read", offset, length, request.offset);
    synchronousRead = true;
    leaveCriticalSection(interrupts);
    bool complete = np3dFileReadNonBlocking(output, file, offset, length);
    while (!complete) complete = np3dResumeFileRead();
    synchronousRead = false;
    return length;
#else
    int interrupts = enterCriticalSection();
#if NP3D_LAUNCH_TRACE && defined(BUILDFATTABLE)
    readCount++;
    bool trace = readCount <= 64 || !(readCount & (readCount - 1));
    if (trace) np3dTraceEvent("virtual ROM read begin (a=offset b=length c=destination)", offset, length, (u32)output);
#endif
    initialize(file);
    if (!np3dRomRead(&state->rom, offset, output, length)) {
        readFailure("ERROR virtual ROM read", offset, length, (u32)output);
    }
#if NP3D_LAUNCH_TRACE && defined(BUILDFATTABLE)
    if (trace) np3dTraceEvent("virtual ROM read complete", offset, length, state->rom.last);
#endif
    leaveCriticalSection(interrupts);
    return length;
#endif
}

#ifndef B4DS
#ifdef NP3D_ASYNC_IO
static void advanceRequest(u32 length)
{
    request.offset += length;
    request.output += length;
    request.length -= length;
    lookup.active = false;
}

static bool readMapAsync(void* context, u32 kind, u32 offset, void* output, u32 length)
{
    (void)context;
    if (kind != NP3D_MAP_SOURCE)
        readFailure("ERROR invalid asynchronous map source", kind, offset, length);
    if (transfer.mapReady) {
        transfer.mapReady = false;
        return true;
    }
    transfer.file = &state->mapFile;
    transfer.output = output;
    transfer.offset = offset;
    transfer.length = length;
    transfer.map = true;
    return false;
}

static bool resumeTransfer(bool start)
{
    if (transfer.active == 1) {
        if (!CARD_CheckCommand(0x33C12)) return false;
        if (getMMCDevice(0)->error & 4)
            readFailure("ERROR asynchronous SD transfer", transfer.offset, transfer.take, getMMCDevice(0)->error);
        if (transfer.skip != UINT32_MAX)
            tonccpy(transfer.output, (u8*)state->sectorBuffer + transfer.skip, transfer.take);
    }
    if (transfer.active) {
        transfer.active = 0;
        transfer.offset += transfer.take;
        transfer.output += transfer.take;
        transfer.length -= transfer.take;
        if (!transfer.map) advanceRequest(transfer.take);
        if (!transfer.length) {
            transfer.mapReady = transfer.map;
            transfer.map = false;
            return true;
        }
    }
    if (!transfer.length) return true;
    if (!start) return false;
    if (transfer.file) {
        if (sdmmc_read16(REG_SDSTATUS1) & TMIO_STAT1_CMD_BUSY) return false;
        transfer.skip = transfer.offset & 511;
        transfer.take = transfer.length;
        if (transfer.take > 0x8000) transfer.take = 0x8000;
        void* output = transfer.output;
        u32 sectors;
        if (transfer.skip || ((u32)output & 3) || transfer.take < 512) {
            if (transfer.take > 512 - transfer.skip) transfer.take = 512 - transfer.skip;
            output = state->sectorBuffer;
            sectors = 1;
        } else {
            sectors = transfer.take / 512;
            transfer.skip = UINT32_MAX;
        }
        u32 sector = fileReadSectors(transfer.file, transfer.offset, &sectors);
        if (!sector) readFailure("ERROR missing runtime FAT cache", transfer.offset, sectors, transfer.file->firstCluster);
        if (transfer.skip == UINT32_MAX) transfer.take = sectors * 512;
        if (CARD_ReadSectorsNonBlocking(sector, sectors, output) != 0x33C12)
            readFailure("ERROR cannot start asynchronous SD read", sector, sectors, (u32)output);
        transfer.active = 1;
    } else {
        u16 spi = REG_AUXSPICNT;
        if ((REG_ROMCTRL & CARD_BUSY) || (spi & CARD_SPI_BUSY)
            || (spi & (CARD_SPI_ENABLE | CARD_SPI_HOLD)) == (CARD_SPI_ENABLE | CARD_SPI_HOLD)) return false;
        transfer.take = 512 - (transfer.offset & 511);
        if (transfer.take > transfer.length) transfer.take = transfer.length;
        u32 cardOffset = transfer.offset & ~511u;
        if (state->cardOffset != cardOffset) {
            readCardBlock(state, cardOffset);
            state->cardOffset = cardOffset;
        }
        tonccpy(transfer.output, (u8*)state->cardBuffer + (transfer.offset & 511), transfer.take);
        advanceRequest(transfer.take);
        transfer.length -= transfer.take;
        transfer.offset += transfer.take;
        transfer.output += transfer.take;
        return !transfer.length;
    }
    return false;
}

bool np3dFileReadSynchronous(void)
{
    return synchronousRead || fileIOLock;
}

void np3dPauseFileIO(void)
{
    int interrupts = enterCriticalSection();
    ++fileIOLock;
    leaveCriticalSection(interrupts);
    while (transfer.active) {
        interrupts = enterCriticalSection();
        resumeTransfer(false);
        leaveCriticalSection(interrupts);
    }
}

void np3dResumeFileIO(void)
{
    int interrupts = enterCriticalSection();
    --fileIOLock;
    leaveCriticalSection(interrupts);
}
#endif

bool np3dFileReadPending(void)
{
    return request.length != 0;
}

bool np3dResumeFileRead(void)
{
#ifdef NP3D_ASYNC_IO
    int interrupts = enterCriticalSection();
    if (fileIOLock) {
        leaveCriticalSection(interrupts);
        return false;
    }
    if (!request.length) {
        leaveCriticalSection(interrupts);
        return true;
    }
    if (transfer.length && !resumeTransfer(true)) {
        leaveCriticalSection(interrupts);
        return false;
    }
    if (!request.length) {
        leaveCriticalSection(interrupts);
        return true;
    }
    Np3dExtent item;
    if (requestFile->fatTableSettings & fatVirtual) {
        if (!np3dRomFind(&state->rom, request.offset, &lookup, &item)) {
            if (!transfer.map) readFailure("ERROR virtual map lookup", request.offset, request.length, lookup.first);
            resumeTransfer(true);
            leaveCriticalSection(interrupts);
            return false;
        }
    } else {
        item.start = request.offset;
        item.source = request.offset;
        item.length = request.length;
        item.kind = 1;
    }
    u32 take = item.length - (request.offset - item.start);
    if (take > request.length) take = request.length;
    u32 offset = item.source + request.offset - item.start;
    if (item.kind == 2) {
        if (item.source > 255) readFailure("ERROR virtual fill value", item.source, request.offset, take);
        if (take > 0x1000) take = 0x1000;
        toncset(request.output, item.source, take);
        advanceRequest(take);
    } else {
        u32 available = item.kind == 0 ? state->rom.launch.cardSize : state->rom.launch.dataSize;
        if ((requestFile->fatTableSettings & fatVirtual)
            && (item.kind > 1 || offset > available || take > available - offset))
            readFailure("ERROR virtual source range", item.kind, offset, take);
        aFile* file = NULL;
        if (!(requestFile->fatTableSettings & fatVirtual)) file = requestFile;
        else if (item.kind == 1) file = &state->patchFile;
        else if (offset < 0x8000 || (state->rom.launch.prefixCluster & NP3D_SOURCE_FILE)) {
            file = &state->prefixFile;
            if (!(state->rom.launch.prefixCluster & NP3D_SOURCE_FILE) && take > 0x8000 - offset) take = 0x8000 - offset;
        } else if (state->rom.launch.twlSize && offset >= state->rom.launch.twlStart
            && offset - state->rom.launch.twlStart < state->rom.launch.twlSize) {
            file = &state->prefixFile;
            u32 left = state->rom.launch.twlSize - (offset - state->rom.launch.twlStart);
            if (take > left) take = left;
            offset = 0x8000 + offset - state->rom.launch.twlStart;
        } else if (state->rom.launch.twlSize && offset < state->rom.launch.twlStart
            && take > state->rom.launch.twlStart - offset) take = state->rom.launch.twlStart - offset;
        transfer.file = file;
        transfer.offset = offset;
        transfer.output = request.output;
        transfer.length = take;
        resumeTransfer(true);
    }
    bool complete = !request.length;
    leaveCriticalSection(interrupts);
    return complete;
#else
    int interrupts = enterCriticalSection();
    u16 spi = REG_AUXSPICNT;
    if (request.length && ((spi & CARD_SPI_BUSY)
        || (spi & (CARD_SPI_ENABLE | CARD_SPI_HOLD)) == (CARD_SPI_ENABLE | CARD_SPI_HOLD))) {
        leaveCriticalSection(interrupts);
        return false;
    }
    if (requestFile->fatTableSettings & fatVirtual) {
        initialize(requestFile);
        if (!np3dRomReadStep(&state->rom, &request)) {
            readFailure("ERROR asynchronous virtual ROM read", request.offset, request.length, (u32)request.output);
        }
    } else if (request.length) {
        u32 take = 0x1000 - (request.offset & 0xfff);
        if (take > request.length) take = request.length;
        if (fileRead((char*)request.output, requestFile, request.offset, take) != take) {
            readFailure("ERROR asynchronous SD file read", request.offset, take, (u32)request.output);
        }
        request.offset += take;
        request.output += take;
        request.length -= take;
    }
    bool complete = !request.length;
    leaveCriticalSection(interrupts);
    return complete;
#endif
}

bool np3dFileReadNonBlocking(char* output, aFile* file, u32 offset, u32 length)
{
    int interrupts = enterCriticalSection();
#ifdef NP3D_ASYNC_IO
    if (request.length) readFailure("ERROR overlapping asynchronous read", offset, length, request.offset);
    if (file->fatTableSettings & fatVirtual) initialize(file);
    if (!state) readFailure("ERROR virtual reader is not initialized", offset, length, file->firstCluster);
    if ((file->fatTableSettings & fatVirtual)
        && (offset > state->rom.launch.romSize || length > state->rom.launch.romSize - offset))
        readFailure("ERROR virtual ROM read range", offset, length, state->rom.launch.romSize);
    lookup.active = false;
    transfer.length = transfer.active = 0;
    transfer.map = transfer.mapReady = false;
#endif
    requestFile = file;
    request.offset = offset;
    request.length = length;
    request.output = (u8*)output;
    bool complete = np3dResumeFileRead();
    leaveCriticalSection(interrupts);
    return complete;
}

#endif

#if !defined(B4DS) || defined(BUILDFATTABLE)
bool np3dOriginalCardCode(aFile* file, u32* code)
{
    if (!(file->fatTableSettings & fatVirtual)) return false;
    initialize(file);
    *code = state->rom.launch.cardCode;
    return true;
}
#endif

#ifdef BUILDFATTABLE
void np3dBuildFatTables(void)
{
#ifndef B4DS
    aFile* files[] = {&bootState.mapFile, &bootState.patchFile, &bootState.prefixFile};
    for (u32 i = 0; i < 3; ++i) {
        if (!files[i]->firstCluster) continue;
        buildFatTableCacheCompressed(files[i]);
        if (!(files[i]->fatTableSettings & fatCached))
            readFailure("ERROR insufficient file cache memory", i, files[i]->firstCluster, files[i]->fatTableCacheSize);
    }
#endif
}

void np3dStoreRuntime(void* output)
{
    tonccpy(output, &bootState, sizeof(bootState));
#ifndef B4DS
    Np3dFatState* stored = output;
    aFile* files[] = {&stored->mapFile, &stored->patchFile, &stored->prefixFile};
    aFile* sources[] = {&bootState.mapFile, &bootState.patchFile, &bootState.prefixFile};
    for (u32 i = 0; i < 3; ++i) {
        if (!(files[i]->fatTableSettings & fatCached)) continue;
        // The loader relocates the runtime state together with its FAT caches.
        files[i]->fatTableCache = (u32*)((u32)files[i]->fatTableCache - (u32)output);
        sources[i]->fatTableSettings &= ~(fatCached | fatCompressed);
        sources[i]->fatTableCache = NULL;
        sources[i]->fatTableCacheSize = 0;
    }
#endif
}
#endif
#endif
