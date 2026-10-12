// test_param_store.cpp — 参数存储序列化/CRC/范围检查（对应开发文档 §3.9.8 + P8 整改）
// C 移植：被测接口改为 param_store.h（C99），gtest 断言保持不变
#include "param_store.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <cstring>
#include <vector>
#include <limits>

static control_params_t makeSample() {
    control_params_t p;
    control_params_init(&p);
    p.rudder_zero = -1.5; p.rudder_left = -28.0; p.rudder_right = 28.0;
    p.ddot_max = 12.0;
    p.k = 0.18; p.t = 9.0;
    p.kp = 1.6; p.kd = 8.6;
    static const gain_point_t tbl[] = {
        {0.0, 4.0, 0, 2.0, 0.8},
        {4.0, 10.0, 0, 1.5, 0.6},
        {10.0, 18.0, 0, 1.2, 0.5},
        {18.0, 25.0, 0, 1.0, 0.4},
    };
    std::memcpy(p.sched_table, tbl, sizeof(tbl));
    p.sched_table_count = sizeof(tbl) / sizeof(tbl[0]);
    p.version = 5;
    p.timestamp = 1234567;
    return p;
}

TEST(ParamStore, SerializeRoundtrip) {
    auto p = makeSample();
    control_params_update_crc(&p);
    uint8_t buf[PARAM_STORE_MAX_PAYLOAD_SIZE];
    size_t len = control_params_serialize(&p, buf, sizeof(buf));
    ASSERT_NE(len, 0u);

    control_params_t q;
    control_params_init(&q);
    ASSERT_TRUE(control_params_deserialize(&q, buf, len));
    EXPECT_DOUBLE_EQ(q.rudder_zero, p.rudder_zero);
    EXPECT_DOUBLE_EQ(q.rudder_left, p.rudder_left);
    EXPECT_DOUBLE_EQ(q.rudder_right, p.rudder_right);
    EXPECT_DOUBLE_EQ(q.ddot_max, p.ddot_max);
    EXPECT_DOUBLE_EQ(q.k, p.k);
    EXPECT_DOUBLE_EQ(q.t, p.t);
    EXPECT_DOUBLE_EQ(q.kp, p.kp);
    EXPECT_DOUBLE_EQ(q.kd, p.kd);
    EXPECT_EQ(q.version, p.version);
    EXPECT_EQ(q.timestamp, p.timestamp);
    ASSERT_EQ(q.sched_table_count, p.sched_table_count);
    for (size_t i = 0; i < q.sched_table_count; ++i) {
        EXPECT_DOUBLE_EQ(q.sched_table[i].speed_min, p.sched_table[i].speed_min);
        EXPECT_DOUBLE_EQ(q.sched_table[i].speed_max, p.sched_table[i].speed_max);
        EXPECT_EQ(q.sched_table[i].sea_state, p.sched_table[i].sea_state);
        EXPECT_DOUBLE_EQ(q.sched_table[i].kp, p.sched_table[i].kp);
        EXPECT_DOUBLE_EQ(q.sched_table[i].kd, p.sched_table[i].kd);
    }
}

TEST(ParamStore, CrcDetectsCorruption) {
    auto p = makeSample();
    control_params_update_crc(&p);
    uint8_t buf[PARAM_STORE_MAX_PAYLOAD_SIZE];
    size_t len = control_params_serialize(&p, buf, sizeof(buf));
    // 篡改一个字节（不碰 crc，crc 在 p.crc 字段，buf 不含 crc）
    buf[5] ^= 0xFF;
    control_params_t q;
    control_params_init(&q);
    ASSERT_TRUE(control_params_deserialize(&q, buf, len));
    q.crc = p.crc;  // 用原 crc 校验
    EXPECT_FALSE(control_params_verify_crc(&q));
}

TEST(ParamStore, CrcSelfExclusion) {
    // P8 整改：CRC 范围不应包含 crc 字段自身
    // serialize() 不含 crc，updateCrc() 后 verifyCrc() 应通过
    auto p = makeSample();
    control_params_update_crc(&p);
    EXPECT_TRUE(control_params_verify_crc(&p));
    // 改 crc 字段本身不应影响校验通过性（crc 不在 CRC 计算范围内）
    uint32_t savedCrc = p.crc;
    p.crc = 0xDEADBEEF;
    EXPECT_FALSE(control_params_verify_crc(&p));  // 错的 crc 当然不通过
    p.crc = savedCrc;
    EXPECT_TRUE(control_params_verify_crc(&p));
}

TEST(ParamStore, ValidateRangeRejectsBad) {
    auto p = makeSample();
    EXPECT_TRUE(control_params_validate_range(&p));
    p.k = -0.1;  // K 必须 > 0
    EXPECT_FALSE(control_params_validate_range(&p));
    p = makeSample();
    p.t = 0.5;   // T 必须 >= 1
    EXPECT_FALSE(control_params_validate_range(&p));
    p = makeSample();
    p.ddot_max = 100.0;  // ddotMax 必须 <= 30
    EXPECT_FALSE(control_params_validate_range(&p));
    p = makeSample();
    p.kd = -1.0;  // Kd 必须 >= 0
    EXPECT_FALSE(control_params_validate_range(&p));
}

// 用内存缓冲模拟 EEPROM（函数指针 + void* user 形式注入）
struct FakeEeprom {
    std::vector<uint8_t> storage;
    uint32_t clock;
    unsigned writes = 0;
    bool failWrite = false;
};

static bool fakeRead(uint8_t* buf, size_t len, void* user) {
    auto* e = static_cast<FakeEeprom*>(user);
    std::memcpy(buf, e->storage.data(), std::min(len, e->storage.size()));
    return true;
}

static bool fakeWrite(const uint8_t* buf, size_t len, void* user) {
    auto* e = static_cast<FakeEeprom*>(user);
    ++e->writes;
    if (e->failWrite) return false;
    if (len > e->storage.size()) e->storage.resize(len);
    std::memcpy(e->storage.data(), buf, len);
    return true;
}

static uint32_t fakeClock(void* user) {
    return static_cast<FakeEeprom*>(user)->clock;
}

TEST(ParamStore, SaveLoadRoundtrip) {
    FakeEeprom eeprom{std::vector<uint8_t>(4096, 0), 1000};

    param_store_t store;
    param_store_init(&store, fakeRead, fakeWrite, fakeClock, &eeprom);
    auto p = makeSample();
    ASSERT_TRUE(param_store_save(&store, &p));
    EXPECT_EQ(p.timestamp, 1000u);  // 自动填时间戳
    EXPECT_EQ(p.version, 6u);     // 版本号 +1

    control_params_t q;
    control_params_init(&q);
    ASSERT_TRUE(param_store_load(&store, &q));
    EXPECT_DOUBLE_EQ(q.k, p.k);
    EXPECT_DOUBLE_EQ(q.kd, p.kd);
    EXPECT_EQ(q.version, 6u);
    EXPECT_EQ(q.timestamp, 1000u);
    EXPECT_TRUE(control_params_verify_crc(&q));
    EXPECT_TRUE(control_params_validate_range(&q));
}

TEST(ParamStore, LoadDetectsCorruption) {
    FakeEeprom eeprom{std::vector<uint8_t>(4096, 0), 0};
    param_store_t store;
    param_store_init(&store, fakeRead, fakeWrite, nullptr, &eeprom);
    auto p = makeSample();
    ASSERT_TRUE(param_store_save(&store, &p));
    // 篡改 payload 中间一字节
    eeprom.storage[10] ^= 0xFF;
    control_params_t q;
    control_params_init(&q);
    EXPECT_FALSE(param_store_load(&store, &q));  // CRC 不匹配
}

TEST(ParamStore, LittleEndianPortable) {
    // P8 整改：显式小端，跨平台一致
    auto p = makeSample();
    p.rudder_zero = 1.0;
    uint8_t buf[PARAM_STORE_MAX_PAYLOAD_SIZE];
    size_t len = control_params_serialize(&p, buf, sizeof(buf));
    ASSERT_GE(len, 8u);
    // rudderZero 是第一个 double，小端 8 字节：3F F0 00 00 00 00 00 00
    EXPECT_EQ(buf[0], 0x00);
    EXPECT_EQ(buf[1], 0x00);
    EXPECT_EQ(buf[2], 0x00);
    EXPECT_EQ(buf[3], 0x00);
    EXPECT_EQ(buf[4], 0x00);
    EXPECT_EQ(buf[5], 0x00);
    EXPECT_EQ(buf[6], 0xF0);
    EXPECT_EQ(buf[7], 0x3F);
}

TEST(ParamStore, InvalidCountsCannotSerializeVerifyOrWrite) {
    for (size_t count : {size_t(33), std::numeric_limits<size_t>::max()}) {
        auto p = makeSample();
        p.sched_table_count = count;
        p.crc = 0; // 空字节 CRC 恰为 0，不允许用这个巧合通过校验。
        const auto before = p;
        uint8_t buf[PARAM_STORE_MAX_PAYLOAD_SIZE];
        std::memset(buf, 0x5a, sizeof(buf));
        EXPECT_EQ(control_params_serialize(&p, buf, sizeof(buf)), 0u);
        EXPECT_EQ(control_params_serialize(&p, buf, SIZE_MAX), 0u);
        EXPECT_FALSE(control_params_update_crc(&p));
        EXPECT_FALSE(control_params_verify_crc(&p));
        EXPECT_FALSE(control_params_validate_range(&p));
        EXPECT_EQ(buf[0], 0x5a);
        FakeEeprom eeprom{std::vector<uint8_t>(4096, 0x5a), 1000};
        param_store_t store;
        param_store_init(&store, fakeRead, fakeWrite, fakeClock, &eeprom);
        EXPECT_FALSE(param_store_save(&store, &p));
        EXPECT_EQ(eeprom.writes, 0u);
        EXPECT_EQ(std::memcmp(&p, &before, sizeof(p)), 0);
        EXPECT_EQ(eeprom.storage.front(), 0x5a);
    }
}

TEST(ParamStore, EmptyAndFullScheduleRoundtrip) {
    for (size_t count : {size_t(0), size_t(32)}) {
        auto p = makeSample();
        p.sched_table_count = count;
        for (size_t i = 0; i < count; ++i)
            p.sched_table[i] = {double(i), double(i+1), 0, 1, .5};
        FakeEeprom eeprom{std::vector<uint8_t>(4096), 1000};
        param_store_t store;
        param_store_init(&store, fakeRead, fakeWrite, fakeClock, &eeprom);
        ASSERT_TRUE(param_store_save(&store, &p));
        control_params_t q;
        control_params_init(&q);
        ASSERT_TRUE(param_store_load(&store, &q));
        EXPECT_EQ(q.sched_table_count, count);
        EXPECT_TRUE(control_params_validate_range(&q));
        EXPECT_TRUE(control_params_verify_crc(&q));
    }
}

TEST(ParamStore, WriteFailureDoesNotCommitMetadata) {
    auto p = makeSample();
    const auto before = p;
    FakeEeprom eeprom{std::vector<uint8_t>(4096), 1000};
    eeprom.failWrite = true;
    param_store_t store;
    param_store_init(&store, fakeRead, fakeWrite, fakeClock, &eeprom);
    EXPECT_FALSE(param_store_save(&store, &p));
    EXPECT_EQ(eeprom.writes, 1u);
    EXPECT_EQ(std::memcmp(&p, &before, sizeof(p)), 0);
}

TEST(ParamStore, TruncatedPayloadAndBadCrcLeaveDestinationUnchanged) {
    auto source = makeSample();
    uint8_t buf[PARAM_STORE_MAX_PAYLOAD_SIZE];
    const size_t n = control_params_serialize(&source, buf, sizeof(buf));
    auto dest = makeSample();
    dest.k = .7;
    const auto before = dest;
    for (size_t len : {size_t(0), size_t(8), n-1}) {
        EXPECT_FALSE(control_params_deserialize(&dest, buf, len));
        EXPECT_EQ(std::memcmp(&dest, &before, sizeof(dest)), 0);
    }
    size_t off = SIZE_MAX;
    EXPECT_FALSE(control_params_deserialize_from(&dest, buf, sizeof(buf), &off));
    EXPECT_EQ(off, SIZE_MAX);
    FakeEeprom eeprom{std::vector<uint8_t>(4096), 1000};
    param_store_t store;
    param_store_init(&store, fakeRead, fakeWrite, fakeClock, &eeprom);
    ASSERT_TRUE(param_store_save(&store, &source));
    eeprom.storage[10] ^= 0xff;
    EXPECT_FALSE(param_store_load(&store, &dest));
    EXPECT_EQ(std::memcmp(&dest, &before, sizeof(dest)), 0);
}

TEST(ParamStore, ValidCrcDoesNotMakeMalformedScheduleValid) {
    for (int fault = 0; fault < 8; ++fault) {
        auto p = makeSample();
        switch (fault) {
        case 0: p.sched_table[0].kp = std::numeric_limits<double>::quiet_NaN(); break;
        case 1: p.sched_table[0].kp = -2; break;
        case 2: p.sched_table[0].kd = -1; break;
        case 3: p.sched_table[0].speed_max = INFINITY; break;
        case 4: p.sched_table[0].speed_min = 4; break;
        case 5: p.sched_table[0].sea_state = 4; break;
        case 6: p.sched_table[1].speed_min = 3; break;
        case 7: std::swap(p.sched_table[0], p.sched_table[1]); break;
        }
        ASSERT_TRUE(control_params_update_crc(&p));
        ASSERT_TRUE(control_params_verify_crc(&p));
        EXPECT_FALSE(control_params_validate_range(&p));
        FakeEeprom eeprom{std::vector<uint8_t>(4096), 1000};
        param_store_t store;
        param_store_init(&store, fakeRead, fakeWrite, fakeClock, &eeprom);
        EXPECT_FALSE(param_store_save(&store, &p));
        EXPECT_EQ(eeprom.writes, 0u);
    }
}

TEST(ParamStore, DefaultParamsAreRuntimeFallbackOnlyAndCannotBeSaved) {
    // 契约锁定：默认参数（k=0, t=0）不满足范围检查，仅作 load 失败后的运行时回退；
    // EEPROM 安全组须为标定产物，param_store_save 必须拒绝默认参数且一字节不写。
    control_params_t p;
    control_params_init(&p);
    EXPECT_FALSE(control_params_validate_range(&p));
    const auto before = p;
    FakeEeprom eeprom{std::vector<uint8_t>(4096, 0x5a), 1000};
    param_store_t store;
    param_store_init(&store, fakeRead, fakeWrite, fakeClock, &eeprom);
    EXPECT_FALSE(param_store_save(&store, &p));
    EXPECT_EQ(eeprom.writes, 0u);
    EXPECT_EQ(eeprom.storage.front(), 0x5a);
    EXPECT_EQ(std::memcmp(&p, &before, sizeof(p)), 0);
}
