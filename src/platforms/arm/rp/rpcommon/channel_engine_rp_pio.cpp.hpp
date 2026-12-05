// IWYU pragma: private

#include "platforms/arm/rp/rpcommon/channel_engine_rp_pio.h"

#include "fl/log/log.h"
#include "fl/math/transposition.h"
#include "fl/stl/align.h"
#include "fl/stl/cstring.h"
#include "fl/stl/utility.h"

namespace fl {

namespace {

// Keep native PL022 SPI preferred whenever the selected pair has a legal
// hardware mux. FLEX_IO owns the remaining arbitrary PIO pin pairs.
bool isNativeSpiPinPair(const SpiChipsetConfig& config) FL_NO_EXCEPT {
    // The seven legal SCK pins are 2, 6, 10, 14, 18, 22 and 26;
    // each pairs with the immediately following MOSI pin.
    return config.clockPin >= 2 && config.clockPin <= 26 &&
           (config.clockPin & 3) == 2 && config.dataPin == config.clockPin + 1;
}

}  // namespace

ChannelEngineRpPio::ChannelEngineRpPio(
    fl::shared_ptr<IRpPioTxPeripheral> peripheral,
    fl::shared_ptr<IRpPioSpiPeripheral> spi_peripheral,
    const char* driver_name,
    TxPeripheralFactory extra_tx_factory) FL_NO_EXCEPT
    : mSpiPeripheral(fl::move(spi_peripheral)), mTxFactory(fl::move(extra_tx_factory)),
      mDriverName(driver_name != nullptr ? driver_name : "FLEX_IO"),
      mNextJob(0), mSpiActive(false), mTxExhausted(false), mActive(false),
      mFailed(false), mLastStartAttempted(false), mLastStartSucceeded(false),
      mLastWordCount(0) {
    if (peripheral) {
        TxSlot slot;
        slot.peripheral = fl::move(peripheral);
        mTxSlots.push_back(fl::move(slot));
    }
}

ChannelEngineRpPio::~ChannelEngineRpPio() {
    releaseInFlight();
    for (TxSlot& slot : mTxSlots) {
        slot.peripheral->abort();
        slot.peripheral->deinitialize();
    }
    if (mSpiPeripheral) {
        mSpiPeripheral->abort();
        mSpiPeripheral->deinitialize();
    }
}

bool ChannelEngineRpPio::canHandle(const ChannelDataPtr& data) const FL_NO_EXCEPT {
    if (!data) return false;
    if (data->isClockless()) {
        if (mTxSlots.empty() || data->getPin() < 0 || data->getPin() > 29) return false;
        const ChipsetTimingConfig& timing = data->getTiming();
        // pio_gen needs at least one cycle in each segment and subtracts two from
        // the low tail instruction. Reject impossible runtime programs early.
        return timing.t1_ns != 0 && timing.t2_ns != 0 && timing.t3_ns != 0 &&
               timing.total_period_ns() >= 250;
    }
    const SpiChipsetConfig* spi = data->getChipset().ptr<SpiChipsetConfig>();
    return mSpiPeripheral && spi != nullptr && spi->dataPin >= 0 && spi->dataPin <= 29 &&
           spi->clockPin >= 0 && spi->clockPin <= 29 && spi->dataPin != spi->clockPin &&
           spi->timing.clock_hz != 0 && !isNativeSpiPinPair(*spi);
}
void ChannelEngineRpPio::enqueue(ChannelDataPtr channelData) FL_NO_EXCEPT {
    if (channelData && canHandle(channelData)) {
        mPendingChannels.push_back(fl::move(channelData));
    }
}

void ChannelEngineRpPio::show() FL_NO_EXCEPT {
    // A frame started with startHeld() may still be going out: the channel
    // manager saw this engine READY while that frame was held, so it didn't
    // wait for it before encoding this one. Wait here as it would have (even
    // if hold mode was switched off since); otherwise this frame stays
    // queued, piles up with the next, and both go out together.
    if (mStartedHeld && mActive) {
        finishStarted();
    }
    if (mActive || mPendingChannels.empty()) {
        return;
    }
    // Newest wins: a frame still held is dropped, never sent.
    if (mHeldFrame) {
        dropHeld();
    }
    mInFlightChannels = fl::move(mPendingChannels);
    mPendingChannels.clear();
    mFailed = false;
    mLastStartAttempted = false;
    mLastStartSucceeded = false;
    mLastWordCount = 0;
    mError.clear();
    mLastError.clear();
    for (const ChannelDataPtr& channel : mInFlightChannels) {
        if (channel) channel->setInUse(true);
    }
    buildJobs();
    if (mHoldStart && holdFrame()) {
        return;
    }
    mActive = true;
    if (!dispatch()) {
        mFailed = true;
        mError = "RP PIO: unable to start queued channel";
    }
}

void ChannelEngineRpPio::buildJobs() FL_NO_EXCEPT {
    mJobs.clear();
    mNextJob = 0;
    mTxExhausted = false;
    size_t index = 0;
    while (index < mInFlightChannels.size()) {
        const ChannelDataPtr& channel = mInFlightChannels[index];
        Job job;
        job.first = index;
        if (channel && channel->isSpi()) {
            job.spi = true;
            mJobs.push_back(job);
            ++index;
            continue;
        }
        // Batch only an adjacent run that is provably safe: same wire timing,
        // XTRA0, byte count, and consecutive pins. This keeps a
        // short/mismatched strip from receiving padding or a different timing
        // waveform; such strips become their own concurrent jobs instead.
        u8 run = 1;
        while (channel && run < 8 && index + run < mInFlightChannels.size()) {
            const ChannelDataPtr& next = mInFlightChannels[index + run];
            if (!next || next->isSpi() || next->getPin() != channel->getPin() + run ||
                next->getTiming() != channel->getTiming() ||
                next->getExtraZeroBitsPerByte() != channel->getExtraZeroBitsPerByte() ||
                next->getData().size() != channel->getData().size()) break;
            ++run;
        }
        job.lanes = run >= 8 ? 8 : run >= 4 ? 4 : run >= 2 ? 2 : 1;
        mJobs.push_back(job);
        index += job.lanes;
    }
}

bool ChannelEngineRpPio::anyActive() const FL_NO_EXCEPT {
    if (mSpiActive) return true;
    for (const TxSlot& slot : mTxSlots) {
        if (slot.active) return true;
    }
    return false;
}

ChannelEngineRpPio::TxSlot* ChannelEngineRpPio::idleTxSlot() FL_NO_EXCEPT {
    for (TxSlot& slot : mTxSlots) {
        if (!slot.active && !slot.held) return &slot;
    }
    if (!mTxFactory || mTxSlots.size() >= kMaxTxSlots) return nullptr;
    fl::shared_ptr<IRpPioTxPeripheral> peripheral = mTxFactory();
    if (!peripheral) return nullptr;
    TxSlot slot;
    slot.peripheral = fl::move(peripheral);
    mTxSlots.push_back(fl::move(slot));
    return &mTxSlots.back();
}

// Start queued jobs, in order, while a free peripheral exists. Returns false
// only when a job cannot start and nothing is running that could free a
// resource for it, i.e. the frame cannot make progress.
bool ChannelEngineRpPio::dispatch() FL_NO_EXCEPT {
    while (mNextJob < mJobs.size()) {
        const Job& job = mJobs[mNextJob];
        const ChannelDataPtr& channel = mInFlightChannels[job.first];
        // Permanent rejections fail the frame now instead of waiting for a
        // resource that will never help (#4620 review).
        if (!canHandle(channel) || channel->getData().empty()) return false;
        // Resources ran out earlier this frame: retry only after a running
        // batch frees its state machine / DMA channel.
        if (mTxExhausted && anyActive()) return true;
        bool started = false;
        if (job.spi) {
            if (mSpiActive) return true;  // wait for the SPI peripheral
            started = startSpi(mNextJob);
        } else {
            TxSlot* slot = idleTxSlot();
            if (slot == nullptr) {
                return anyActive();  // wait for a slot to free up
            }
            started = startClockless(*slot, mNextJob);
        }
        if (!started) {
            if (!anyActive()) return false;
            // Out of PIO/DMA resources while other batches are on the wire
            // (their SMs can starve PIO SPI too): wait and retry when one
            // finishes.
            mTxExhausted = true;
            return true;
        }
        ++mNextJob;
    }
    return true;
}

IChannelDriver::DriverState ChannelEngineRpPio::poll() FL_NO_EXCEPT {
    if (!mDeferredError.empty()) {
        mLastError = mDeferredError;
        mDeferredError.clear();
        return DriverState(DriverState::ERROR, mLastError.c_str());
    }
    if (mFailed) return fail(mError.c_str());
    if (!mActive) return DriverState::READY;

    if (mSpiActive) {
        if (!mSpiPeripheral) return fail("RP PIO SPI: missing peripheral");
        if (mSpiPeripheral->hasError()) return fail("RP PIO SPI: peripheral error");
        if (!mSpiPeripheral->isDmaBusy() && mSpiPeripheral->isTerminalComplete()) {
            mSpiPeripheral->deinitialize();
            mSpiActive = false;
            mTxExhausted = false;  // freed resources: queued jobs may start
        }
    }
    for (TxSlot& slot : mTxSlots) {
        if (!slot.active) continue;
        IRpPioTxPeripheral& peripheral = *slot.peripheral;
        if (peripheral.hasError()) return fail("RP PIO: peripheral error");
        if (peripheral.isDmaBusy()) continue;
        if (!peripheral.isTerminalComplete()) continue;
        if (!slot.latchPending) {
            slot.latchStartUs = peripheral.nowMicros();
            slot.latchPending = true;
        }
        if (static_cast<u32>(peripheral.nowMicros() - slot.latchStartUs) <
            slot.latchDurationUs) {
            continue;
        }
        slot.latchPending = false;
        slot.active = false;
        slot.words.clear();
        peripheral.deinitialize();
        mTxExhausted = false;  // freed resources: queued jobs may start
    }

    if (!dispatch()) {
        return fail(mJobs[mNextJob].spi ? "RP PIO SPI: unable to start queued channel"
                                        : "RP PIO: unable to start queued channel");
    }
    if (mNextJob >= mJobs.size() && !anyActive()) {
        releaseInFlight();
        mActive = false;
        return DriverState::READY;
    }
    // BUSY only while a queued job still needs poll() to start it. Once every
    // job is with its DMA (or in its latch gap) the CPU has nothing left to
    // do, so report DRAINING and let FastLED.show() return during the
    // transfer. The transfer reads the engine's own words buffer, and the next
    // frame's onBeginFrame() waits for READY, so frames cannot overlap. (Not
    // for a frame started by startHeld(): the manager saw READY while it was
    // held, so show() waits for it instead, in finishStarted().)
    return mNextJob < mJobs.size() ? DriverState::BUSY : DriverState::DRAINING;
}

bool ChannelEngineRpPio::startSpi(size_t job_index) FL_NO_EXCEPT {
    const ChannelDataPtr& channel = mInFlightChannels[mJobs[job_index].first];
    if (!canHandle(channel) || !mSpiPeripheral) return false;
    const fl::vector_psram<u8>& input = channel->getData();
    const SpiChipsetConfig& chipset = channel->getChipset().get<SpiChipsetConfig>();
    if (input.empty()) return false;
    RpPioSpiConfig config;
    config.mosi_pin = static_cast<u8>(chipset.dataPin);
    config.sck_pin = static_cast<u8>(chipset.clockPin);
    config.clock_hz = chipset.timing.clock_hz;
    if (!mSpiPeripheral->configure(config)) return false;
    mSpiWords.clear();
    mSpiWords.reserve(input.size());
    for (u8 byte : input) {
        mSpiWords.push_back(static_cast<u32>(byte) << 24);
    }
    mLastStartAttempted = true;
    mLastWordCount = mSpiWords.size();
    mLastStartSucceeded = mSpiPeripheral->startTxDma(mSpiWords.data(), mSpiWords.size());
    mSpiActive = mLastStartSucceeded;
    return mLastStartSucceeded;
}

bool ChannelEngineRpPio::startClockless(TxSlot& slot, size_t job_index) FL_NO_EXCEPT {
    return prepareClockless(slot, job_index, true) && startPrepared(slot);
}

bool ChannelEngineRpPio::prepareClockless(TxSlot& slot, size_t job_index, bool warnIfStuck) FL_NO_EXCEPT {
    const Job& job = mJobs[job_index];
    const ChannelDataPtr& channel = mInFlightChannels[job.first];
    if (!canHandle(channel)) return false;
    const fl::vector_psram<u8>& input = channel->getData();
    if (input.empty()) return false;
    RpPioTxConfig config;
    config.tx_pin = static_cast<u8>(channel->getPin());
    config.lane_count = job.lanes;
    config.timing = channel->getTiming();
    config.packed = channel->getExtraZeroBitsPerByte() == 0;
    if (!slot.peripheral->configure(config)) {
        // configure() also rejects unencodable timing or an out-of-range
        // pin/lane layout; resource exhaustion (every PIO block's state
        // machines, instruction memory, or the DMA channels taken, e.g. by a
        // USB stack) is the usual cause for an otherwise valid strip.
        if (warnIfStuck && !anyActive()) {
            FL_WARN_ONCE("RP PIO: cannot set up pin " << static_cast<u32>(config.tx_pin)
                    << " x" << static_cast<u32>(config.lane_count)
                    << " lanes: invalid pin/timing, or no free PIO state machine, "
                       "program space or DMA channel on any PIO block. Frame "
                       "dropped. FASTLED_RP2040_CLOCKLESS_PIO=0 selects the "
                       "blocking bit-bang controller.");
        }
        return false;
    }

    const u8 extra_zero_bits = channel->getExtraZeroBitsPerByte();
    const u8 lanes = job.lanes;
    fl::vector<u32>& words = slot.words;
    words.clear();
    size_t transfers = 0;
    if (extra_zero_bits == 0) {
        // Packed (#4621): each data byte becomes an 8*lanes-bit column of
        // bit-planes, MSB plane first and lane 0 in each plane's LSB, split
        // into transfers of rpPioPackedTransferBytes(lanes) bytes (high
        // half first for 8 lanes). DMA memory equals the data size, and
        // the stream holds no padding, so no partial extra LED symbol.
        // Lane 0 must be the plane's LSB: `mov pins, x` writes x bit 0 to
        // the base pin, and lane 0 is the channel on the base pin.
        const u8 unit = rpPioPackedTransferBytes(lanes);
        const size_t total_bytes = input.size() * lanes;
        words.resize((total_bytes + 3u) / 4u, 0u);
        // Look each lane's data up once, not once per bit.
        const u8* lane_data[8] = {};
        for (u8 lane = 0; lane < lanes; ++lane) {
            lane_data[lane] = mInFlightChannels[job.first + lane]->getData().data();
        }
        size_t byte_offset = 0;
        for (size_t byte_index = 0; byte_index < input.size(); ++byte_index) {
            // One byte from each lane; lanes beyond `lanes` stay 0. Aligned
            // because transpose8x1 loads it as two 32-bit words, which fault
            // when unaligned on Cortex-M0+.
            FL_ALIGNAS(4) u8 column[8] = {};
            for (u8 lane = 0; lane < lanes; ++lane) {
                column[lane] = lane_data[lane][byte_index];
            }
            // transpose8x1 stores planes 3..0 as its first word and planes
            // 7..4 as its second, each with the higher plane in the higher
            // byte and lane 0 in each plane's bit 0: already the transfer
            // words, no byte reordering needed.
            FL_ALIGNAS(4) u8 planes[8];
            fl::transpose8x1(column, planes);
            // Aligned 4-byte copies: plain word loads, no type punning.
            u32 low = 0;   // planes 3..0
            u32 high = 0;  // planes 7..4
            fl::memcpy(&low, planes, sizeof(low));
            fl::memcpy(&high, planes + sizeof(low), sizeof(high));
            if (lanes == 8) {
                words[byte_offset / 4u] = high;
                words[byte_offset / 4u + 1u] = low;
            } else {
                // 8 planes of `lanes` bits, MSB plane first.
                u32 packed = 0;
                for (int shift = 24; shift >= 0; shift -= 8) {
                    packed = (packed << lanes) | ((high >> shift) & 0xFFu);
                }
                for (int shift = 24; shift >= 0; shift -= 8) {
                    packed = (packed << lanes) | ((low >> shift) & 0xFFu);
                }
                // Store transfers little-endian: DMA reads narrow transfers
                // from ascending byte addresses.
                words[byte_offset / 4u] |= packed << (8u * (byte_offset % 4u));
            }
            byte_offset += lanes;
        }
        transfers = total_bytes / unit;
    } else {
        // XTRA0 chipsets (GE8822, GW6205) expect that many zero bits after
        // every byte, which breaks byte alignment: fall back to one 32-bit
        // word per bit-plane (plane in the MSBs), zero planes for the tail.
        words.reserve(input.size() * (8u + extra_zero_bits));
        for (size_t byte_index = 0; byte_index < input.size(); ++byte_index) {
            for (int bit = 7; bit >= 0; --bit) {
                u32 plane = 0;
                for (u8 lane = 0; lane < lanes; ++lane) {
                    const u8 value = mInFlightChannels[job.first + lane]->getData()[byte_index];
                    plane |= static_cast<u32>((value >> bit) & 1u) << lane;
                }
                words.push_back(plane << (32u - lanes));
            }
            for (u8 extra = 0; extra < extra_zero_bits; ++extra) {
                words.push_back(0u);
            }
        }
        transfers = words.size();
    }
    slot.transfers = transfers;
    const ChipsetTimingConfig& timing = channel->getTiming();
    slot.latchDurationUs = timing.reset_us;
    // Every lane sends input.size() bytes, each 8 bits plus any XTRA0 zeros.
    constexpr u64 kBitsPerByte = 8;
    constexpr u64 kNsPerUs = 1000;
    const u64 bit_ns = static_cast<u64>(timing.t1_ns) + timing.t2_ns + timing.t3_ns;
    const u64 bits = static_cast<u64>(input.size()) * (kBitsPerByte + extra_zero_bits);
    slot.durationUs = static_cast<u32>(bits * bit_ns / kNsPerUs) + timing.reset_us;
    return true;
}

bool ChannelEngineRpPio::startPrepared(TxSlot& slot) FL_NO_EXCEPT {
    mLastStartAttempted = true;
    mLastWordCount = slot.transfers;
    mLastStartSucceeded = slot.peripheral->startTxDma(slot.words.data(), slot.transfers);
    if (!mLastStartSucceeded) {
        slot.peripheral->deinitialize();
        slot.words.clear();
        return false;
    }
    slot.active = true;
    slot.latchPending = false;
    return true;
}

bool ChannelEngineRpPio::holdFrame() FL_NO_EXCEPT {
    for (const Job& job : mJobs) {
        if (job.spi) return false;
    }
    // Every batch needs a TX peripheral of its own, all held at once.
    for (size_t job_index = 0; job_index < mJobs.size(); ++job_index) {
        TxSlot* slot = idleTxSlot();
        if (slot == nullptr || !prepareClockless(*slot, job_index, false)) {
            dropHeld();
            return false;
        }
        slot->held = true;
    }
    // The words hold the whole frame now: release the channels, so the next
    // frame can be encoded while this one waits.
    for (const ChannelDataPtr& channel : mInFlightChannels) {
        if (channel) channel->setInUse(false);
    }
    mInFlightChannels.clear();
    mJobs.clear();
    mNextJob = 0;
    mHeldFrame = true;
    return true;
}

void ChannelEngineRpPio::dropHeld() FL_NO_EXCEPT {
    for (TxSlot& slot : mTxSlots) {
        if (!slot.held) continue;
        slot.held = false;
        slot.peripheral->deinitialize();
        slot.words.clear();
    }
    mHeldFrame = false;
}

void ChannelEngineRpPio::finishStarted() FL_NO_EXCEPT {
    if (mTxSlots.empty()) return;
    const IRpPioTxPeripheral& clock = *mTxSlots.front().peripheral;
    const u32 startUs = clock.nowMicros();
    // An error poll() reports here (a held batch that didn't start) is kept
    // for the next poll(), and the rest of the frame is still waited for:
    // stopping early would leave this frame queued to pile up with the next.
    // poll() reports a kept error only once, and a peripheral error ends the
    // frame (mActive false), so this ends.
    fl::string error;
    while (mActive) {
        if (poll() == DriverState::ERROR) {
            error = mLastError;
        }
        if (mActive && static_cast<u32>(clock.nowMicros() - startUs) > mStartedLimitUs) {
            fail("RP PIO: a started frame didn't finish sending");
            FL_WARN("RP PIO: a started frame didn't finish sending; aborted");
            error = mLastError;
        }
    }
    if (!error.empty()) {
        mDeferredError = error;
    }
    mStartedHeld = false;
}

bool ChannelEngineRpPio::startHeld() FL_NO_EXCEPT {
    if (!mHeldFrame) return false;
    mHeldFrame = false;
    bool started = true;
    u32 longestUs = 0;
    for (TxSlot& slot : mTxSlots) {
        if (!slot.held) continue;
        slot.held = false;
        longestUs = fl::max(longestUs, slot.durationUs);
        started = startPrepared(slot) && started;
    }
    mLastStartSucceeded = started;
    if (!started) {
        mDeferredError = "RP PIO: a held frame's batch didn't start";
        FL_WARN("RP PIO: a held frame's batch didn't start; it was dropped");
    }
    // poll() then follows it like any frame; it has no jobs left to dispatch.
    mActive = anyActive();
    mStartedHeld = mActive;
    mStartedLimitUs = longestUs + longestUs / kStartedFrameMarginDivisor + kStartedFrameMarginUs;
    return started;
}

void ChannelEngineRpPio::releaseInFlight() FL_NO_EXCEPT {
    for (const ChannelDataPtr& channel : mInFlightChannels) {
        if (channel) channel->setInUse(false);
    }
    mInFlightChannels.clear();
    mJobs.clear();
    mNextJob = 0;
    mSpiWords.clear();
    mSpiActive = false;
    mTxExhausted = false;
    for (TxSlot& slot : mTxSlots) {
        slot.words.clear();
        slot.active = false;
        slot.latchPending = false;
        slot.held = false;
    }
    mHeldFrame = false;
    mStartedHeld = false;
}

IChannelDriver::DriverState ChannelEngineRpPio::fail(const char* message) FL_NO_EXCEPT {
    mLastError = message;
    for (TxSlot& slot : mTxSlots) {
        slot.peripheral->abort();
        slot.peripheral->deinitialize();
    }
    if (mSpiPeripheral) {
        mSpiPeripheral->abort();
        mSpiPeripheral->deinitialize();
    }
    releaseInFlight();
    mActive = false;
    mFailed = false;
    return DriverState(DriverState::ERROR, mLastError.c_str());
}

}  // namespace fl
