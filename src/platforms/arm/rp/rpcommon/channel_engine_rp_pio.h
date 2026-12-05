#pragma once

// IWYU pragma: private

#include "fl/channels/data.h"
#include "fl/channels/driver.h"
#include "fl/stl/function.h"
#include "fl/stl/shared_ptr.h"
#include "fl/stl/vector.h"
#include "platforms/arm/rp/rpcommon/irp_pio_spi_peripheral.h"
#include "platforms/arm/rp/rpcommon/irp_pio_tx_peripheral.h"

namespace fl {

/// Unified RP PIO FLEX_IO engine. It serves clockless LED protocols and
/// mode-0 SPI: the latter is the arbitrary-pin fallback when SPI0/SPI1 cannot
/// route the requested pin pair. Consecutive clockless lanes are batched only
/// when timing and length exactly match.
///
/// Independent clockless batches (non-consecutive pins, different lengths or
/// timings) transmit concurrently, each on its own state machine + DMA
/// channel, when `extra_tx_factory` can supply more TX peripherals (#4620).
/// Without a factory, or once PIO/DMA resources run out, the remaining
/// batches wait for a busy one to finish and reuse its peripheral.
class ChannelEngineRpPio final : public IChannelDriver {
  public:
    using TxPeripheralFactory = fl::function<fl::shared_ptr<IRpPioTxPeripheral>()>;

    /// Maximum concurrently transmitting clockless batches (TX peripherals):
    /// one PIO block's state machines, so an engine's extra slots never
    /// crowd out the other PIO blocks' engines.
    static constexpr u8 kMaxTxSlots = 4;

    explicit ChannelEngineRpPio(fl::shared_ptr<IRpPioTxPeripheral> peripheral,
                                fl::shared_ptr<IRpPioSpiPeripheral> spi_peripheral =
                                    fl::shared_ptr<IRpPioSpiPeripheral>(),
                                const char* driver_name = "FLEX_IO",
                                TxPeripheralFactory extra_tx_factory =
                                    TxPeripheralFactory()) FL_NO_EXCEPT;
    ~ChannelEngineRpPio() override;

    bool canHandle(const ChannelDataPtr& data) const FL_NO_EXCEPT override;
    void enqueue(ChannelDataPtr channelData) FL_NO_EXCEPT override;
    void show() FL_NO_EXCEPT override;
    DriverState poll() FL_NO_EXCEPT override;

    bool isActive() const FL_NO_EXCEPT { return mActive; }

    /// Hold mode (off by default) splits sending a frame in two, so it can
    /// start at an exact time: show() configures the state machines and packs
    /// the frame into DMA words, then holds it; startHeld() then only starts
    /// the DMA. Packing (milliseconds for hundreds of LEDs, varying with flash
    /// cache misses) moves out of the timing-critical moment.
    ///
    /// A held frame no longer needs its channel data, so poll() reports READY
    /// and the next frame can be encoded meanwhile. A show() while a frame is
    /// held drops the held one (newest wins). A frame that can't be held whole
    /// (SPI, or more batches than TX peripherals) starts at once, as without
    /// hold mode.
    ///
    /// startHeld() makes the engine busy without the channel manager knowing
    /// (it saw READY while the frame was held, and its onBeginFrame() won't
    /// wait), so show() itself waits for a frame startHeld() started, even if
    /// hold mode was switched off meanwhile. Failures of a held frame (a
    /// batch that didn't start, or a frame that didn't finish) are reported
    /// by the next poll() as ERROR.
    void setHoldStart(bool hold) FL_NO_EXCEPT { mHoldStart = hold; }
    bool holdStart() const FL_NO_EXCEPT { return mHoldStart; }
    /// Whether a frame is held, waiting for startHeld().
    bool hasHeld() const FL_NO_EXCEPT { return mHeldFrame; }
    /// Starts the held frame's DMA. Returns false if none was held, or if a
    /// start failed (that batch is dropped, and the next poll() reports it).
    bool startHeld() FL_NO_EXCEPT;
    const fl::string& lastError() const FL_NO_EXCEPT { return mLastError; }
    bool lastStartAttempted() const FL_NO_EXCEPT { return mLastStartAttempted; }
    bool lastStartSucceeded() const FL_NO_EXCEPT { return mLastStartSucceeded; }
    size_t lastWordCount() const FL_NO_EXCEPT { return mLastWordCount; }

    fl::string getName() const FL_NO_EXCEPT override {
        return fl::string::from_literal(mDriverName);
    }
    Capabilities getCapabilities() const FL_NO_EXCEPT override {
        return Capabilities(true, true);
    }

  private:
    /// One clockless batch: `lanes` consecutive in-flight channels.
    struct Job {
        size_t first = 0;
        u8 lanes = 1;
        bool spi = false;
    };

    /// One TX peripheral (state machine + DMA) and the batch it carries.
    struct TxSlot {
        fl::shared_ptr<IRpPioTxPeripheral> peripheral;
        fl::vector<u32> words;
        /// DMA transfers in `words` (packed transfers can be narrower than
        /// a word).
        size_t transfers = 0;
        /// How long the batch takes to go out, reset gap included.
        u32 durationUs = 0;
        u32 latchStartUs = 0;
        /// The reset gap after this batch, kept with the slot because a held
        /// frame's channels are released before it is sent.
        u32 latchDurationUs = 0;
        bool active = false;
        bool latchPending = false;
        /// Packed and configured, waiting for startHeld().
        bool held = false;
    };

    void buildJobs() FL_NO_EXCEPT;
    bool dispatch() FL_NO_EXCEPT;
    bool startClockless(TxSlot& slot, size_t job_index) FL_NO_EXCEPT;
    /// Configures `slot` for the job and packs its words, without starting.
    /// `warnIfStuck`: warn when the frame can't be set up at all (not when
    /// holdFrame() only tries, and falls back to starting it at once).
    bool prepareClockless(TxSlot& slot, size_t job_index, bool warnIfStuck) FL_NO_EXCEPT;
    /// Starts a prepared slot's DMA.
    bool startPrepared(TxSlot& slot) FL_NO_EXCEPT;
    /// Prepares every job of the in-flight frame and holds it. Returns false
    /// (holding nothing) if the frame can't be held whole.
    bool holdFrame() FL_NO_EXCEPT;
    /// Releases a held frame's slots without sending it.
    void dropHeld() FL_NO_EXCEPT;
    /// Polls until a frame started with startHeld() has gone out, failing it
    /// if that takes much longer than the frame should (mStartedLimitUs).
    void finishStarted() FL_NO_EXCEPT;
    /// Added to a started frame's own length before giving up on it: a
    /// fixed margin, plus 1/kStartedFrameMarginDivisor of the length (the PIO
    /// rounds each bit's phases to whole cycles, so a long frame can run a
    /// few percent over its nominal length).
    static constexpr u32 kStartedFrameMarginUs = 10000;
    static constexpr u32 kStartedFrameMarginDivisor = 8;
    bool startSpi(size_t job_index) FL_NO_EXCEPT;
    TxSlot* idleTxSlot() FL_NO_EXCEPT;
    bool anyActive() const FL_NO_EXCEPT;
    void releaseInFlight() FL_NO_EXCEPT;
    DriverState fail(const char* message) FL_NO_EXCEPT;

    fl::shared_ptr<IRpPioSpiPeripheral> mSpiPeripheral;
    TxPeripheralFactory mTxFactory;
    const char* mDriverName;
    fl::vector<TxSlot> mTxSlots;
    fl::vector<ChannelDataPtr> mPendingChannels;
    fl::vector<ChannelDataPtr> mInFlightChannels;
    fl::vector<Job> mJobs;
    fl::vector<u32> mSpiWords;
    size_t mNextJob;
    bool mSpiActive;
    bool mHoldStart = false;
    bool mHeldFrame = false;
    /// The active frame was started by startHeld() (show() must wait for it).
    bool mStartedHeld = false;
    /// How long show() waits for that frame, counted from when it starts
    /// waiting (the frame may already have been going out for a while).
    u32 mStartedLimitUs = 0;
    /// A held frame's failure, for the next poll() to report: show() clears
    /// mLastError for each new frame, so it is kept here meanwhile.
    fl::string mDeferredError;
    bool mTxExhausted;
    bool mActive;
    bool mFailed;
    bool mLastStartAttempted;
    bool mLastStartSucceeded;
    size_t mLastWordCount;
    fl::string mError;
    fl::string mLastError;
};

}  // namespace fl
