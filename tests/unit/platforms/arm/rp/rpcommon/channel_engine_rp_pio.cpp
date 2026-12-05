/// @file channel_engine_rp_pio.cpp
/// @brief Host lifecycle tests for RP PIO FLEX_IO TX.

#include "test.h"

#include "fl/channels/data.h"
#include "fl/channels/manager.h"
#include "fl/chipsets/spi.h"
#include "fl/chipsets/led_timing.h"
#include "fl/stl/move.h"
#include "fl/stl/shared_ptr.h"
#include "platforms/arm/rp/rpcommon/channel_engine_rp_pio.h"
#include "platforms/arm/rp/rpcommon/rp_pio_peripheral_mock.h"

FL_TEST_FILE(FL_FILEPATH) {

using namespace fl;

namespace {

fl::shared_ptr<IRpPioTxPeripheral> createTxMockPeripheral() {
    class MockWrapper final : public IRpPioTxPeripheral {
      public:
        bool configure(const RpPioTxConfig& config) FL_NO_EXCEPT override {
            return RpPioTxPeripheralMock::instance().configure(config);
        }
        bool startTxDma(const u32* words, size_t word_count) FL_NO_EXCEPT override {
            return RpPioTxPeripheralMock::instance().startTxDma(words, word_count);
        }
        bool isDmaBusy() const FL_NO_EXCEPT override {
            return RpPioTxPeripheralMock::instance().isDmaBusy();
        }
        bool isTerminalComplete() const FL_NO_EXCEPT override {
            return RpPioTxPeripheralMock::instance().isTerminalComplete();
        }
        bool hasError() const FL_NO_EXCEPT override {
            return RpPioTxPeripheralMock::instance().hasError();
        }
        u32 nowMicros() const FL_NO_EXCEPT override {
            return RpPioTxPeripheralMock::instance().nowMicros();
        }
        void abort() FL_NO_EXCEPT override { RpPioTxPeripheralMock::instance().abort(); }
        void deinitialize() FL_NO_EXCEPT override {
            RpPioTxPeripheralMock::instance().deinitialize();
        }
    };
    return fl::make_shared<MockWrapper>();
}

fl::shared_ptr<IRpPioSpiPeripheral> createSpiMockPeripheral() {
    class MockWrapper final : public IRpPioSpiPeripheral {
      public:
        bool configure(const RpPioSpiConfig& config) FL_NO_EXCEPT override {
            return RpPioSpiPeripheralMock::instance().configure(config);
        }
        bool startTxDma(const u32* words, size_t word_count) FL_NO_EXCEPT override {
            return RpPioSpiPeripheralMock::instance().startTxDma(words, word_count);
        }
        bool isDmaBusy() const FL_NO_EXCEPT override {
            return RpPioSpiPeripheralMock::instance().isDmaBusy();
        }
        bool isTerminalComplete() const FL_NO_EXCEPT override {
            return RpPioSpiPeripheralMock::instance().isTerminalComplete();
        }
        bool hasError() const FL_NO_EXCEPT override {
            return RpPioSpiPeripheralMock::instance().hasError();
        }
        u32 nowMicros() const FL_NO_EXCEPT override {
            return RpPioSpiPeripheralMock::instance().nowMicros();
        }
        void abort() FL_NO_EXCEPT override { RpPioSpiPeripheralMock::instance().abort(); }
        void deinitialize() FL_NO_EXCEPT override {
            RpPioSpiPeripheralMock::instance().deinitialize();
        }
    };
    return fl::make_shared<MockWrapper>();
}

RpPioTxPeripheralMock& resetTxMock() {
    RpPioTxPeripheralMock& mock = RpPioTxPeripheralMock::instance();
    mock.reset();
    return mock;
}

RpPioSpiPeripheralMock& resetSpiMock() {
    RpPioSpiPeripheralMock& mock = RpPioSpiPeripheralMock::instance();
    mock.reset();
    return mock;
}

ChannelDataPtr makeChannel(int pin, const fl::vector_psram<u8>& bytes) {
    fl::vector_psram<u8> copy = bytes;
    return ChannelData::create(pin, makeTimingConfig<TIMING_WS2812_800KHZ>(),
                               fl::move(copy));
}

ChannelDataPtr makeSpiChannel(int mosi_pin, int sck_pin, u32 clock_hz,
                              const fl::vector_psram<u8>& bytes) {
    fl::vector_psram<u8> copy = bytes;
    return ChannelData::create(SpiChipsetConfig(
                                   mosi_pin, sck_pin, SpiEncoder::apa102(clock_hz)),
                               fl::move(copy));
}

}  // namespace

FL_TEST_CASE("RP PIO TX waits for terminal state after DMA") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x00);
    bytes.push_back(0xFF);
    bytes.push_back(0xAA);
    bytes.push_back(0x55);
    auto channel = makeChannel(2, bytes);
    engine.enqueue(channel);
    engine.show();
    FL_REQUIRE(channel->isInUse());
    // Packed single lane (#4621): one DMA byte per data byte, read
    // little-endian by an 8-bit DMA -> 00 FF AA 55 on the wire.
    FL_CHECK(peripheral.lastConfig.packed);
    FL_CHECK_EQ(peripheral.transferCount, static_cast<size_t>(4));
    FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(peripheral.capturedWords[0], 0x55AAFF00u);
    FL_CHECK_EQ(engine.lastWordCount(), static_cast<size_t>(4));
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);  // only DMA left: show() may return
    peripheral.dmaBusy = false;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    FL_CHECK(channel->isInUse());
    peripheral.terminal = true;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    peripheral.timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);
    FL_CHECK_FALSE(channel->isInUse());
    FL_CHECK_EQ(peripheral.deinitializeCalls, 1);
}

FL_TEST_CASE("RP PIO TX preserves pending work and cleans up errors") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    fl::vector_psram<u8> firstBytes;
    firstBytes.push_back(0x12);
    fl::vector_psram<u8> secondBytes;
    secondBytes.push_back(0x34);
    auto first = makeChannel(3, firstBytes);
    auto second = makeChannel(4, secondBytes);
    engine.enqueue(first);
    engine.show();
    engine.enqueue(second);
    FL_CHECK_FALSE(second->isInUse());
    peripheral.error = true;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::ERROR);
    FL_CHECK_FALSE(first->isInUse());
    FL_CHECK_FALSE(second->isInUse());
    FL_CHECK_EQ(engine.lastError(), fl::string("RP PIO: peripheral error"));
    FL_CHECK_FALSE(engine.isActive());
    FL_CHECK(peripheral.abortCalls > 0);
    FL_CHECK(peripheral.deinitializeCalls > 0);
}

FL_TEST_CASE("RP PIO TX rejects a failed second queued start") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x42);
    auto first = makeChannel(5, bytes);
    auto second = makeChannel(7, bytes); // non-consecutive: must serialize
    engine.enqueue(first);
    engine.enqueue(second);
    engine.show();
    peripheral.dmaBusy = false;
    peripheral.terminal = true;
    FL_REQUIRE_EQ(engine.poll(), IChannelDriver::DriverState::BUSY);  // second strip still queued
    peripheral.timeUs += 1000;
    peripheral.configureOk = false;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::ERROR);
    FL_CHECK_FALSE(first->isInUse());
    FL_CHECK_FALSE(second->isInUse());
}

FL_TEST_CASE("RP PIO TX batches only equal-length consecutive compatible lanes") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    fl::vector_psram<u8> leftBytes;
    leftBytes.push_back(0x80);
    fl::vector_psram<u8> rightBytes;
    rightBytes.push_back(0x00);
    auto left = makeChannel(10, leftBytes);
    auto right = makeChannel(11, rightBytes);
    engine.enqueue(left);
    engine.enqueue(right);
    engine.show();
    FL_REQUIRE_EQ(peripheral.lastConfig.tx_pin, 10);
    FL_REQUIRE_EQ(peripheral.lastConfig.lane_count, 2);
    // One 16-bit transfer per data byte: 8 two-bit planes, MSB plane first,
    // lane 0 (the base pin) in each plane's LSB.
    FL_CHECK_EQ(peripheral.transferCount, static_cast<size_t>(1));
    FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(peripheral.capturedWords[0], 0x00004000u);
    peripheral.dmaBusy = false;
    peripheral.terminal = true;
    FL_REQUIRE_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    peripheral.timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);
    FL_CHECK_FALSE(left->isInUse());
    FL_CHECK_FALSE(right->isInUse());
}

FL_TEST_CASE("RP PIO TX appends XTRA0 zero bits after every byte") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    fl::vector_psram<u8> bytes;
    bytes.push_back(0xFF);
    bytes.push_back(0x81);
    auto channel = makeChannel(4, bytes);
    channel->setExtraZeroBitsPerByte(4);  // GE8822 / GW6205
    engine.enqueue(channel);
    engine.show();
    FL_CHECK_FALSE(peripheral.lastConfig.packed);  // XTRA0 breaks byte packing
    FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(24));
    for (size_t index = 0; index < 8; ++index) {
        FL_CHECK_EQ(peripheral.capturedWords[index], 0x80000000u);
    }
    for (size_t index = 8; index < 12; ++index) {
        FL_CHECK_EQ(peripheral.capturedWords[index], 0u);
    }
    FL_CHECK_EQ(peripheral.capturedWords[12], 0x80000000u);  // 0x81 MSB
    for (size_t index = 13; index < 19; ++index) {
        FL_CHECK_EQ(peripheral.capturedWords[index], 0u);
    }
    FL_CHECK_EQ(peripheral.capturedWords[19], 0x80000000u);  // 0x81 LSB
    for (size_t index = 20; index < 24; ++index) {
        FL_CHECK_EQ(peripheral.capturedWords[index], 0u);
    }
}

FL_TEST_CASE("RP PIO TX does not batch lanes with different XTRA0") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x80);
    auto left = makeChannel(10, bytes);
    auto right = makeChannel(11, bytes);
    right->setExtraZeroBitsPerByte(4);
    engine.enqueue(left);
    engine.enqueue(right);
    engine.show();
    FL_CHECK_EQ(peripheral.lastConfig.lane_count, 1);
    FL_CHECK_EQ(peripheral.transferCount, static_cast<size_t>(1));
}

FL_TEST_CASE("RP PIO TX runs independent strips concurrently") {
    RpPioTxPeripheralMock& primary = resetTxMock();
    fl::vector<fl::shared_ptr<RpPioTxPeripheralMock>> extras;
    ChannelEngineRpPio engine(
        createTxMockPeripheral(), fl::shared_ptr<IRpPioSpiPeripheral>(), "PIO0",
        [&extras]() -> fl::shared_ptr<IRpPioTxPeripheral> {
            auto mock = fl::make_shared<RpPioTxPeripheralMock>();
            extras.push_back(mock);
            return mock;
        });
    fl::vector_psram<u8> shortBytes;
    shortBytes.push_back(0xFF);
    fl::vector_psram<u8> longBytes;
    longBytes.push_back(0x00);
    longBytes.push_back(0x00);
    auto first = makeChannel(5, shortBytes);
    auto second = makeChannel(9, longBytes);  // other pin, other length
    engine.enqueue(first);
    engine.enqueue(second);
    engine.show();
    // Both strips are on the wire at once, each on its own peripheral.
    FL_REQUIRE_EQ(extras.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(primary.lastConfig.tx_pin, 5);
    FL_CHECK_EQ(primary.transferCount, static_cast<size_t>(1));
    FL_CHECK_EQ(extras[0]->lastConfig.tx_pin, 9);
    FL_CHECK_EQ(extras[0]->transferCount, static_cast<size_t>(2));
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);  // both strips started

    // The short strip finishes first; the long one keeps the frame alive.
    primary.dmaBusy = false;
    primary.terminal = true;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);  // latch starts
    primary.timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);  // second still sending
    FL_CHECK_EQ(primary.deinitializeCalls, 1);  // short strip released its SM
    FL_CHECK(first->isInUse());  // frame not complete yet
    extras[0]->dmaBusy = false;
    extras[0]->terminal = true;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    extras[0]->timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);
    FL_CHECK_FALSE(first->isInUse());
    FL_CHECK_FALSE(second->isInUse());
    FL_CHECK_EQ(primary.deinitializeCalls, 1);
    FL_CHECK_EQ(extras[0]->deinitializeCalls, 1);
}

FL_TEST_CASE("RP PIO TX queues strips when no extra PIO resources are free") {
    RpPioTxPeripheralMock& primary = resetTxMock();
    fl::vector<fl::shared_ptr<RpPioTxPeripheralMock>> extras;
    ChannelEngineRpPio engine(
        createTxMockPeripheral(), fl::shared_ptr<IRpPioSpiPeripheral>(), "PIO0",
        [&extras]() -> fl::shared_ptr<IRpPioTxPeripheral> {
            auto mock = fl::make_shared<RpPioTxPeripheralMock>();
            mock->configureOk = false;  // every other SM / DMA is taken
            extras.push_back(mock);
            return mock;
        });
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x42);
    auto first = makeChannel(5, bytes);
    auto second = makeChannel(9, bytes);
    engine.enqueue(first);
    engine.enqueue(second);
    engine.show();
    FL_CHECK_EQ(primary.startCalls, 1);
    FL_CHECK_EQ(primary.lastConfig.tx_pin, 5);
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::BUSY);
    const int extraConfigures = extras.empty() ? 0 : extras[0]->configureCalls;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::BUSY);
    // No retry storm while the frame waits for the busy strip.
    FL_CHECK_EQ(extras.empty() ? 0 : extras[0]->configureCalls, extraConfigures);

    primary.dmaBusy = false;
    primary.terminal = true;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::BUSY);  // second strip still queued
    primary.timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);  // second strip started
    FL_CHECK_EQ(primary.startCalls, 2);
    FL_CHECK_EQ(primary.lastConfig.tx_pin, 9);
    primary.dmaBusy = false;
    primary.timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    primary.timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);
    FL_CHECK_FALSE(first->isInUse());
    FL_CHECK_FALSE(second->isInUse());
}

FL_TEST_CASE("RP PIO TX selects four and eight lane batches only for full runs") {
    for (u8 lanes = 4; lanes <= 8; lanes = static_cast<u8>(lanes * 2)) {
        RpPioTxPeripheralMock& peripheral = resetTxMock();
        ChannelEngineRpPio engine(createTxMockPeripheral());
        fl::vector_psram<u8> bytes;
        bytes.push_back(0xFF);
        for (u8 lane = 0; lane < lanes; ++lane) {
            engine.enqueue(makeChannel(12 + lane, bytes));
        }
        engine.show();
        FL_CHECK_EQ(peripheral.lastConfig.lane_count, lanes);
        // 4 lanes: one 32-bit column; 8 lanes: two words, planes 7..4 first.
        const size_t words = lanes == 8 ? 2 : 1;
        FL_CHECK_EQ(peripheral.transferCount, words);
        FL_REQUIRE_EQ(peripheral.capturedWords.size(), words);
        for (size_t index = 0; index < words; ++index) {
            FL_CHECK_EQ(peripheral.capturedWords[index], 0xFFFFFFFFu);
        }
    }
}

FL_TEST_CASE("RP PIO TX hold mode packs the frame and starts it only on startHeld()") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x00);
    bytes.push_back(0xFF);
    bytes.push_back(0xAA);
    bytes.push_back(0x55);
    auto channel = makeChannel(2, bytes);
    engine.enqueue(channel);
    engine.show();
    // Configured and packed, but nothing on the wire yet; the channel data
    // is no longer needed, so the next frame may be encoded at once.
    FL_CHECK_EQ(peripheral.configureCalls, 1);
    FL_CHECK_EQ(peripheral.startCalls, 0);
    FL_CHECK(engine.hasHeld());
    FL_CHECK_FALSE(channel->isInUse());
    FL_CHECK_FALSE(engine.isActive());
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);

    FL_REQUIRE(engine.startHeld());
    FL_CHECK_FALSE(engine.hasHeld());
    FL_CHECK_EQ(peripheral.startCalls, 1);
    // The same words as a frame started at once.
    FL_CHECK_EQ(peripheral.transferCount, static_cast<size_t>(4));
    FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(peripheral.capturedWords[0], 0x55AAFF00u);
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    peripheral.dmaBusy = false;
    peripheral.terminal = true;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);  // the latch gap
    peripheral.timeUs += 1000;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);
    FL_CHECK_EQ(peripheral.deinitializeCalls, 1);
    FL_CHECK_FALSE(engine.startHeld());  // nothing held any more
}

FL_TEST_CASE("RP PIO TX hold mode: a new frame replaces a held one") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    fl::vector_psram<u8> first;
    first.push_back(0x11);
    fl::vector_psram<u8> second;
    second.push_back(0x22);
    engine.enqueue(makeChannel(2, first));
    engine.show();
    engine.enqueue(makeChannel(2, second));
    engine.show();
    // The first frame was dropped (its peripheral released), never sent.
    FL_CHECK_EQ(peripheral.deinitializeCalls, 1);
    FL_CHECK_EQ(peripheral.startCalls, 0);
    FL_REQUIRE(engine.startHeld());
    FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(peripheral.capturedWords[0] & 0xFFu, 0x22u);
}

FL_TEST_CASE("RP PIO TX hold mode starts at once what it can't hold") {
    // One TX peripheral and no factory: two separate strips can't both be
    // held, so the frame starts as without hold mode.
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x42);
    auto first = makeChannel(5, bytes);
    auto second = makeChannel(7, bytes);  // non-consecutive: two batches
    engine.enqueue(first);
    engine.enqueue(second);
    engine.show();
    FL_CHECK_FALSE(engine.hasHeld());
    FL_CHECK_EQ(peripheral.startCalls, 1);
    FL_CHECK(first->isInUse());
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::BUSY);  // second still queued
}

FL_TEST_CASE("RP PIO TX hold mode: show() while a started frame is still sending waits for it, then holds once") {
    // The channel manager saw the engine READY while the frame was held and
    // doesn't wait at the next frame's start; startHeld() made the engine busy
    // behind its back. show() must not leave the new frame queued (it would
    // pile up with the next one and go out twice).
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    fl::vector_psram<u8> first;
    first.push_back(0x11);
    fl::vector_psram<u8> second;
    second.push_back(0x22);
    engine.enqueue(makeChannel(2, first));
    engine.show();
    FL_REQUIRE(engine.startHeld());
    FL_REQUIRE(engine.isActive());
    // The first frame has finished sending; its reset gap passes while show()
    // waits (the clock runs by itself, as on hardware).
    peripheral.dmaBusy = false;
    peripheral.terminal = true;
    peripheral.autoAdvanceUs = 100;
    auto next = makeChannel(2, second);
    engine.enqueue(next);
    engine.show();
    FL_CHECK(engine.hasHeld());
    FL_CHECK_FALSE(next->isInUse());
    FL_CHECK_EQ(peripheral.startCalls, 1);
    FL_REQUIRE(engine.startHeld());
    FL_CHECK_EQ(peripheral.startCalls, 2);
    // One batch, the new frame's, not both frames' channels together.
    FL_CHECK_EQ(peripheral.transferCount, static_cast<size_t>(1));
    FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(peripheral.capturedWords[0] & 0xFFu, 0x22u);
}

FL_TEST_CASE("RP PIO TX hold mode: a started frame that never finishes fails instead of hanging show()") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x11);
    engine.enqueue(makeChannel(2, bytes));
    engine.show();
    FL_REQUIRE(engine.startHeld());
    // The DMA never finishes; the mock's clock moves on only by itself.
    peripheral.autoAdvanceUs = 1000;
    engine.enqueue(makeChannel(2, bytes));
    engine.show();
    FL_CHECK_FALSE(engine.isActive());
    FL_CHECK(peripheral.abortCalls > 0);
    // Reported, although show() went on to hold the new frame.
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::ERROR);
    FL_CHECK_EQ(engine.lastError(), fl::string("RP PIO: a started frame didn't finish sending"));
}

FL_TEST_CASE("RP PIO TX hold mode: a batch that fails to start is reported by the next poll()") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x11);
    engine.enqueue(makeChannel(2, bytes));
    engine.show();
    peripheral.startOk = false;
    FL_CHECK_FALSE(engine.startHeld());
    FL_CHECK_FALSE(engine.lastStartSucceeded());
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::ERROR);
    FL_CHECK_EQ(engine.lastError(), fl::string("RP PIO: a held frame's batch didn't start"));
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);
}

FL_TEST_CASE("RP PIO TX hold mode holds, drops and starts a frame over several TX peripherals") {
    RpPioTxPeripheralMock& primary = resetTxMock();
    fl::vector<fl::shared_ptr<RpPioTxPeripheralMock>> extras;
    ChannelEngineRpPio engine(
        createTxMockPeripheral(), fl::shared_ptr<IRpPioSpiPeripheral>(), "PIO0",
        [&extras]() -> fl::shared_ptr<IRpPioTxPeripheral> {
            auto mock = fl::make_shared<RpPioTxPeripheralMock>();
            extras.push_back(mock);
            return mock;
        });
    engine.setHoldStart(true);
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x42);
    engine.enqueue(makeChannel(5, bytes));
    engine.enqueue(makeChannel(9, bytes));  // another batch
    engine.show();
    FL_REQUIRE(engine.hasHeld());
    FL_REQUIRE_EQ(extras.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(primary.startCalls, 0);
    FL_CHECK_EQ(extras[0]->startCalls, 0);
    // A new frame drops both held batches.
    engine.enqueue(makeChannel(5, bytes));
    engine.enqueue(makeChannel(9, bytes));
    engine.show();
    FL_CHECK_EQ(primary.deinitializeCalls, 1);
    FL_CHECK_EQ(extras[0]->deinitializeCalls, 1);
    FL_REQUIRE(engine.startHeld());
    FL_CHECK_EQ(primary.startCalls, 1);
    FL_CHECK_EQ(extras[0]->startCalls, 1);
    FL_CHECK_EQ(primary.lastConfig.tx_pin, 5);
    FL_CHECK_EQ(extras[0]->lastConfig.tx_pin, 9);
}

FL_TEST_CASE("RP PIO TX hold mode: show() also waits after hold mode is switched off") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    fl::vector_psram<u8> first;
    first.push_back(0x11);
    fl::vector_psram<u8> second;
    second.push_back(0x22);
    engine.enqueue(makeChannel(2, first));
    engine.show();
    FL_REQUIRE(engine.startHeld());
    engine.setHoldStart(false);
    peripheral.dmaBusy = false;
    peripheral.terminal = true;
    peripheral.autoAdvanceUs = 100;
    engine.enqueue(makeChannel(2, second));
    engine.show();
    // Started at once (hold mode is off), alone: one batch, the new frame.
    FL_CHECK_EQ(peripheral.startCalls, 2);
    FL_CHECK_EQ(peripheral.transferCount, static_cast<size_t>(1));
    FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(1));
    FL_CHECK_EQ(peripheral.capturedWords[0] & 0xFFu, 0x22u);
}

FL_TEST_CASE("RP PIO TX hold mode: a long started frame isn't cut off") {
    // 15000 bytes on one WS2812 lane: 15000 * 8 bits * 1.25 us = 150 ms.
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    engine.setHoldStart(true);
    constexpr size_t kBytes = 15000;
    fl::vector_psram<u8> bytes;
    for (size_t i = 0; i < kBytes; ++i) bytes.push_back(0x55);
    engine.enqueue(makeChannel(2, bytes));
    engine.show();
    FL_REQUIRE(engine.startHeld());
    // It finishes at 140 ms; show() waits that long without giving up.
    peripheral.busyUntilUs = 140000;
    peripheral.autoAdvanceUs = 1000;
    fl::vector_psram<u8> next;
    next.push_back(0x22);
    engine.enqueue(makeChannel(2, next));
    engine.show();
    FL_CHECK_EQ(peripheral.abortCalls, 0);
    FL_CHECK(engine.hasHeld());
}

FL_TEST_CASE("RP PIO TX hold mode: one batch failing to start doesn't stop show() waiting for the others") {
    RpPioTxPeripheralMock& primary = resetTxMock();
    fl::vector<fl::shared_ptr<RpPioTxPeripheralMock>> extras;
    ChannelEngineRpPio engine(
        createTxMockPeripheral(), fl::shared_ptr<IRpPioSpiPeripheral>(), "PIO0",
        [&extras]() -> fl::shared_ptr<IRpPioTxPeripheral> {
            auto mock = fl::make_shared<RpPioTxPeripheralMock>();
            extras.push_back(mock);
            return mock;
        });
    engine.setHoldStart(true);
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x42);
    engine.enqueue(makeChannel(5, bytes));
    engine.enqueue(makeChannel(9, bytes));  // another batch
    engine.show();
    FL_REQUIRE_EQ(extras.size(), static_cast<size_t>(1));
    extras[0]->startOk = false;
    FL_CHECK_FALSE(engine.startHeld());  // pin 9's batch didn't start
    FL_REQUIRE(engine.isActive());       // pin 5's is going out
    // Pin 5's batch finishes at 5 ms; show() must wait for it.
    primary.busyUntilUs = 5000;
    primary.autoAdvanceUs = 100;
    auto next5 = makeChannel(5, bytes);
    auto next9 = makeChannel(9, bytes);
    engine.enqueue(next5);
    engine.enqueue(next9);
    engine.show();
    FL_CHECK_FALSE(engine.isActive());
    FL_CHECK(engine.hasHeld());  // the new frame is held, not left queued
    FL_CHECK_FALSE(next5->isInUse());
    FL_CHECK_FALSE(next9->isInUse());
    FL_CHECK_EQ(primary.abortCalls, 0);
    // The failed start is still reported.
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::ERROR);
    FL_CHECK_EQ(engine.lastError(), fl::string("RP PIO: a held frame's batch didn't start"));
}

FL_TEST_CASE("RP PIO TX hold mode off: show() starts at once, startHeld() does nothing") {
    RpPioTxPeripheralMock& peripheral = resetTxMock();
    ChannelEngineRpPio engine(createTxMockPeripheral());
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x42);
    engine.enqueue(makeChannel(2, bytes));
    engine.show();
    FL_CHECK_EQ(peripheral.startCalls, 1);
    FL_CHECK_FALSE(engine.hasHeld());
    FL_CHECK_FALSE(engine.startHeld());
    FL_CHECK_EQ(peripheral.startCalls, 1);
}

FL_TEST_CASE("RP PIO TX packs multi-lane planes MSB-plane first, lane 0 in the plane LSB") {
    for (u8 lanes = 4; lanes <= 8; lanes = static_cast<u8>(lanes * 2)) {
        RpPioTxPeripheralMock& peripheral = resetTxMock();
        ChannelEngineRpPio engine(createTxMockPeripheral());
        for (u8 lane = 0; lane < lanes; ++lane) {
            fl::vector_psram<u8> bytes;
            // lane 0: MSB set (first plane, plane bit 0); last lane: LSB set
            // (last plane, plane's top bit).
            bytes.push_back(lane == 0 ? 0x80 : lane == lanes - 1 ? 0x01 : 0x00);
            engine.enqueue(makeChannel(12 + lane, bytes));
        }
        engine.show();
        if (lanes == 4) {
            FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(1));
            FL_CHECK_EQ(peripheral.capturedWords[0], 0x10000008u);
        } else {
            FL_REQUIRE_EQ(peripheral.capturedWords.size(), static_cast<size_t>(2));
            FL_CHECK_EQ(peripheral.capturedWords[0], 0x01000000u);  // planes 7..4
            FL_CHECK_EQ(peripheral.capturedWords[1], 0x00000080u);  // planes 3..0
        }
    }
}

FL_TEST_CASE("RP PIO TX packed words match a bit-by-bit reference for 1/2/4/8 lanes") {
    // Reference: the original per-bit packing. Each data byte becomes 8
    // bit-planes, MSB plane first, lane 0 in each plane's LSB; 8 lanes store
    // planes 7..4 then 3..0 as two words, fewer lanes OR their column into
    // the words little-endian.
    u32 seed = 0x12345678u;
    auto next = [&seed]() -> u8 {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<u8>(seed >> 24);
    };
    const u8 laneCounts[] = {1, 2, 4, 8};
    const size_t lengths[] = {1, 3, 4, 7, 150};
    for (u8 lanes : laneCounts) {
        for (size_t length : lengths) {
            RpPioTxPeripheralMock& peripheral = resetTxMock();
            ChannelEngineRpPio engine(createTxMockPeripheral());
            fl::vector<fl::vector_psram<u8>> data;
            for (u8 lane = 0; lane < lanes; ++lane) {
                fl::vector_psram<u8> bytes;
                for (size_t i = 0; i < length; ++i) bytes.push_back(next());
                data.push_back(bytes);
                engine.enqueue(makeChannel(12 + lane, bytes));
            }
            engine.show();
            FL_REQUIRE_EQ(peripheral.lastConfig.lane_count, lanes);

            fl::vector<u32> expected((length * lanes + 3u) / 4u, 0u);
            size_t offset = 0;
            for (size_t index = 0; index < length; ++index) {
                u32 high = 0;
                u32 low = 0;
                for (int bit = 7; bit >= 0; --bit) {
                    u32 plane = 0;
                    for (u8 lane = 0; lane < lanes; ++lane) {
                        plane |= static_cast<u32>((data[lane][index] >> bit) & 1u) << lane;
                    }
                    if (lanes == 8) {
                        u32& half = bit >= 4 ? high : low;
                        half = (half << 8) | plane;
                    } else {
                        low = (low << lanes) | plane;
                    }
                }
                if (lanes == 8) {
                    expected[offset / 4u] = high;
                    expected[offset / 4u + 1u] = low;
                } else {
                    expected[offset / 4u] |= low << (8u * (offset % 4u));
                }
                offset += lanes;
            }
            FL_REQUIRE_EQ(peripheral.capturedWords.size(), expected.size());
            for (size_t i = 0; i < expected.size(); ++i) {
                FL_CHECK_EQ(peripheral.capturedWords[i], expected[i]);
            }
        }
    }
}

FL_TEST_CASE("RP FLEX_IO PIO SPI sends arbitrary pin pairs") {
    resetTxMock();
    RpPioSpiPeripheralMock& spi = resetSpiMock();
    ChannelEngineRpPio engine(createTxMockPeripheral(), createSpiMockPeripheral());
    fl::vector_psram<u8> bytes;
    bytes.push_back(0xA5);
    bytes.push_back(0x5A);
    auto channel = makeSpiChannel(5, 9, 4000000, bytes);
    FL_REQUIRE(engine.canHandle(channel));
    FL_CHECK(engine.getCapabilities().supportsClockless);
    FL_CHECK(engine.getCapabilities().supportsSpi);
    FL_CHECK_EQ(engine.getName(), fl::string("FLEX_IO"));
    engine.enqueue(channel);
    engine.show();
    FL_CHECK(channel->isInUse());
    FL_CHECK_EQ(spi.lastConfig.mosi_pin, 5);
    FL_CHECK_EQ(spi.lastConfig.sck_pin, 9);
    FL_CHECK_EQ(spi.lastConfig.clock_hz, 4000000u);
    FL_REQUIRE_EQ(spi.capturedWords.size(), static_cast<size_t>(2));
    FL_CHECK_EQ(spi.capturedWords[0], 0xA5000000u);
    FL_CHECK_EQ(spi.capturedWords[1], 0x5A000000u);
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    spi.dmaBusy = false;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::DRAINING);
    spi.terminal = true;
    FL_CHECK_EQ(engine.poll(), IChannelDriver::DriverState::READY);
    FL_CHECK_FALSE(channel->isInUse());
    FL_CHECK_EQ(spi.deinitializeCalls, 1);
}

FL_TEST_CASE("RP PIO instances preserve distinct concrete driver names") {
    resetTxMock();
    const fl::shared_ptr<IRpPioSpiPeripheral> no_spi;
    auto pio0 = fl::make_shared<ChannelEngineRpPio>(
        createTxMockPeripheral(), no_spi, "PIO0");
    auto pio1 = fl::make_shared<ChannelEngineRpPio>(
        createTxMockPeripheral(), no_spi, "PIO1");
    auto pio2 = fl::make_shared<ChannelEngineRpPio>(
        createTxMockPeripheral(), no_spi, "PIO2");

    ChannelManager& manager = ChannelManager::instance();
    manager.clearAllDrivers();
    manager.addDriver(4, pio0);
    manager.addDriver(3, pio1);
    manager.addDriver(2, pio2);

    FL_CHECK_EQ(manager.getDriverCount(), static_cast<fl::size>(3));
    FL_CHECK(manager.getDriverByName("PIO0") != nullptr);
    FL_CHECK(manager.getDriverByName("PIO1") != nullptr);
    FL_CHECK(manager.getDriverByName("PIO2") != nullptr);
    manager.clearAllDrivers();
}

FL_TEST_CASE("RP FLEX_IO defers native SPI pin pairs to the hardware driver") {
    resetTxMock();
    resetSpiMock();
    ChannelEngineRpPio engine(createTxMockPeripheral(), createSpiMockPeripheral());
    fl::vector_psram<u8> bytes;
    bytes.push_back(0x01);
    // Preserve every native mux pair and reject invalid GPIOs while allowing
    // arbitrary distinct pin pairs to use PIO.
    const int native_pairs[][2] = {
        {3, 2}, {7, 6}, {19, 18}, {23, 22}, {11, 10}, {15, 14}, {27, 26}
    };
    for (int mosi = -1; mosi <= 30; ++mosi) {
        for (int sck = -1; sck <= 30; ++sck) {
            bool native = false;
            for (const auto& pair : native_pairs) {
                native |= mosi == pair[0] && sck == pair[1];
            }
            const bool expected = mosi >= 0 && mosi <= 29 && sck >= 0 &&
                                  sck <= 29 && mosi != sck && !native;
            FL_CHECK_EQ(engine.canHandle(makeSpiChannel(mosi, sck, 4000000, bytes)),
                        expected);
        }
    }
}

}  // FL_TEST_FILE
