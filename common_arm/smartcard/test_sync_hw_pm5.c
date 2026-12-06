//-----------------------------------------------------------------------------
// Temporary FM4442 synchronous card test for the PM5 smartcard adapter.
// Extracted from armsrc/at32_unit_test.c and adapted to the SPI front end.
// See: https://github.com/xianglin1998/proxmark3/blob/567df28462fcd619ba23d2c4939b064fa1e1d6d8/armsrc/at32_unit_test.c
//-----------------------------------------------------------------------------
#include "smartcard_hw_pm5.h"
#include "smartcard_apis.h"

#include "at32f435_437.h"
#include "gpio_apis.h"
#include "ticks_apis.h"
#include "dbprint.h"
#include "pm3_cmd.h"
#include "cmd.h"
#include "string.h"

// For test is Hardware working
void LowLevelTest(void) {
#define TEST_VCC_VOLTAGE_CHANGE 1
#define TEST_OFFN_STATUS_READ 1
#define TEST_RESET 1
#define TEST_CLK_DIV 1
    uint8_t value;
    while (1) {
#if TEST_VCC_VOLTAGE_CHANGE
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 0);
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_VCC, 0);
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 1);
        Dbprintf("test: 1.8v");
        SpinDelay(1000);

        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 0);
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_VCC, 1);
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 1);
        Dbprintf("test: 3v");
        SpinDelay(1000);

        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 0);
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_VCC, 2);
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 1);
        Dbprintf("test: 5v");
        SpinDelay(1000);

        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 0);
        Dbprintf("test: close");
        SpinDelay(1000);
#endif
#if TEST_OFFN_STATUS_READ
        SmartCard_HwTestCtrlRead(SC_PM5_REG_OFFN, &value, 1);
        Dbprintf("test: offn = %d", value);
#endif
#if TEST_RESET
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_RST, 1);
        SmartCard_HwTestCtrlRead(SC_PM5_REG_RST, &value, 1);
        Dbprintf("test: rst = %d", value);
        SpinDelay(1000);

        SmartCard_HwTestCtrlWrite(SC_PM5_REG_RST, 0);
        SmartCard_HwTestCtrlRead(SC_PM5_REG_RST, &value, 1);
        Dbprintf("test: rst = %d", value);
        SpinDelay(1000);
#endif
#if TEST_CLK_DIV
        SmartCard_HwTestClkPWM(); // clk pwm, frequency is SC_PM5_CLKIN_HZ
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_VCC, 1); // 3.3v
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CLK_DIV, 2); // frequency/2=3600000=3.6mhz
        SmartCard_HwTestCtrlWrite(SC_PM5_REG_CARD_CTRL, 1); // vccen
        Dbprintf("test: clk");
        SpinDelay(1000);
        SpinDelay(1000);
        SpinDelay(1000);
#endif
    }
}

void SmartCard_SyncTest(void) {
    StartTicks();
    SmartCard_HwOpen();

    smart_card_atr_t card;
    memset(&card, 0, sizeof(card));
    uint8_t atr[50] = {0};
    uint8_t atr_len = 0;
    uint8_t data[20] = {0};
    bool ret = false;

    gpio_init_type gpio_init_struct;
    gpio_default_para_init(&gpio_init_struct);

    // PA11: front-end clock; PA4: card I/O.
    gpio_init_struct.gpio_drive_strength = GPIO_DRIVE_STRENGTH_STRONGER;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;
    gpio_init_struct.gpio_pins = GPIO_PINS_11;
    gpio_init_struct.gpio_pull = GPIO_PULL_NONE;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_bits_reset(GPIOA, GPIO_PINS_11);

    gpio_init_struct.gpio_mode = GPIO_MODE_INPUT;
    gpio_init_struct.gpio_pins = GPIO_PINS_4;
    gpio_init_struct.gpio_pull = GPIO_PULL_UP;
    gpio_init(GPIOA, &gpio_init_struct);

    // 底层接口测试
    LowLevelTest();

    if (SmartCard_HwTestCtrlWrite(0x01, 1) == false) {
        Dbprintf("sync: no SPI link");
        reply_ng(CMD_SMART_ATR, PM3_ETIMEOUT, NULL, 0);
        return;
    }

    // ---------------- FM4442 同步卡测试 ----------------
    // 复位/ATR 部分保持原来已经验证可用的写法，一个字都没动。
    // 命令部分按 SLE4432/4442 手册 2.2~2.5 节实现：
    //   1. 每字节 LSB 先发，I/O 在 CLK 低电平期间改变，卡片在 CLK 上升沿采样
    //   2. 命令 = START(CLK 高时 I/O 下降) + 3 字节 + 1 个附加时钟 + STOP(CLK 高时 I/O 上升)
    //   3. 读命令后必须补足 m 个时钟，否则卡片停在 outgoing data 模式，后面的 START 会被丢弃
    //   4. 写命令进入 processing 模式：卡片先把 I/O 拉低，处理完释放成高阻 Z，据此判断结束
    //   5. 改数据前必须先过 PSC 认证，否则 38H 写命令被静默忽略（这是之前读回 0xFF 的根因）
    //   6. CLK 7~50kHz，高/低电平各 >= 9us，这里用 12us（约 41.7kHz）
    uint8_t  fm_cmd[13][3];  // 命令 3 字节
    uint8_t  fm_kind[13];    // 0 = processing（写），1 = 读
    uint8_t  fm_nb[13];      // 读命令采样字节数
    uint16_t fm_pad[13];     // 读命令总共需要的时钟数 m
    uint8_t  fm_exp[13];     // 期望值，0xFF 表示不比较
    uint8_t  fm_res[13][4];  // 读回结果
    uint8_t  fm_n;           // 本遍事务条数
    uint8_t  fm_ec;          // 错误计数器
    uint8_t  fm_old = 0xFF;  // 主存储区 [0x20] 原值
    uint8_t  fm_pat[3];
    bool     fm_low_seen;
    bool     fm_done;
    uint16_t fm_k;

    // 命令帧时钟数：手册规定是 24bit + 1 个附加时钟后接 STOP（共 25 个时钟）。
    // 如果某批卡片实测写不进去，把这里改成 true，会在 STOP 前再补一个时钟（共 26 个）。
    const bool fm_extra_clk = false;

    // Select fXTAL (no divider): XTAL1 directly clocks the FM4442.
    data[0] = 3;
    ret = SmartCard_HwTestCtrlWrite(0x05, data[0]);
    Dbprintf("Set smartcard clock to %s, Write %s\n",
        data[0] == 0 ? "fXTAL/8" : (data[0] == 1 ? "fXTAL/4" : (data[0] == 2 ? "fXTAL/2" : "fXTAL")),
        ret ? "success" : "failed");

    // Hold reset low while activating the card, with the external clock low.
    data[0] = 0;
    ret = SmartCard_HwTestCtrlWrite(0x04, data[0]);
    data[0] = 1;
    ret = SmartCard_HwTestCtrlWrite(0x02, data[0]);
    Dbprintf("Activate synchronous card: %s\n", ret ? "success" : "failed");
    SpinDelay(10);

    for (uint8_t bit = 0; bit < 15; ++bit) {
        gpio_bits_set(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);
        gpio_bits_reset(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);
    }

    // while (1) {} // TODO 测试

    // A rising reset edge initializes the FM4442 address and exposes DO0.
    data[0] = 1;
    ret = SmartCard_HwTestCtrlWrite(0x04, data[0]);
    SpinDelayUsPrecision(12);

    // gpio_bits_set(GPIOA, GPIO_PINS_11);
    // SpinDelayUsPrecision(12);
    // gpio_bits_reset(GPIOA, GPIO_PINS_11);
    // SpinDelayUsPrecision(12);

    gpio_bits_set(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);
    gpio_bits_reset(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);

    data[0] = 0;
    ret = SmartCard_HwTestCtrlWrite(0x04, data[0]);
    SpinDelayUsPrecision(12);

    // FM4442 synchronous reset response is 32 bits, LSB first, MSB last.

    memset(atr, 0, sizeof(atr));
    atr_len = 0;
    for (uint8_t bit = 0; bit < 32; ++bit) {
        if (GpioInputStatus(GPIOA, GPIO_PINS_4)) {
            atr[bit / 8] |= (uint8_t)(1u << (bit % 8));
        }
        if ((bit & 7u) == 7u) {
            ++atr_len;
        }
        gpio_bits_set(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);
        gpio_bits_reset(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);
    }

    Dbprintf("FM4442 synchronous reset response:");
    for (uint8_t i = 0; i < atr_len; ++i) {
        Dbprintf(" %02x", atr[i]);
    }
    Dbprintf("\n");

    // 手册：第 33 个时钟把 I/O 释放成高阻 Z，ATR 结束、卡片进入命令模式
    gpio_bits_set(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);
    gpio_bits_reset(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);

    // ---- 第一条命令：READ SECURITY MEMORY (31H)，先拿到错误计数器 ----
    // 命令发送：I/O 切成开漏输出，写 1 即释放总线（板上有上拉）
    gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
    gpio_init_struct.gpio_pull = GPIO_PULL_UP;
    gpio_init_struct.gpio_pins = GPIO_PINS_4;
    gpio_init(GPIOA, &gpio_init_struct);
    gpio_bits_set(GPIOA, GPIO_PINS_4);
    gpio_bits_reset(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);                   // t1: START 前 I/O 高电平 >= 10us
    gpio_bits_set(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);
    gpio_bits_reset(GPIOA, GPIO_PINS_4);        // START: CLK 高时 I/O 下降
    SpinDelayUsPrecision(12);                   // t3
    gpio_bits_reset(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);

    fm_cmd[0][0] = 0x31;
    fm_cmd[0][1] = 0x00;
    fm_cmd[0][2] = 0x00;
    for (uint8_t bi = 0; bi < 3; ++bi) {
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if ((fm_cmd[0][bi] >> bit) & 1u) {
                gpio_bits_set(GPIOA, GPIO_PINS_4);
            } else {
                gpio_bits_reset(GPIOA, GPIO_PINS_4);
            }
            SpinDelayUsPrecision(12);           // t4: 建立时间
            gpio_bits_set(GPIOA, GPIO_PINS_11);
            SpinDelayUsPrecision(12);
            gpio_bits_reset(GPIOA, GPIO_PINS_11);
            SpinDelayUsPrecision(12);
        }
    }

    if (fm_extra_clk) {                         // 可选：再多一个时钟
        gpio_bits_set(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);
        gpio_bits_reset(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);
    }
    gpio_bits_reset(GPIOA, GPIO_PINS_4);        // CLK 低时先拉低 I/O
    SpinDelayUsPrecision(12);                   // t5
    gpio_bits_set(GPIOA, GPIO_PINS_11);          // 附加时钟（第 25 个）
    SpinDelayUsPrecision(12);
    gpio_bits_set(GPIOA, GPIO_PINS_4);          // STOP: CLK 高时 I/O 上升
    SpinDelayUsPrecision(12);                   // t6
    gpio_bits_reset(GPIOA, GPIO_PINS_11);
    SpinDelayUsPrecision(12);

    // 接收：I/O 切回输入（原来 ATR 就是这么读的）
    gpio_init_struct.gpio_mode = GPIO_MODE_INPUT;
    gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    gpio_init_struct.gpio_pull = GPIO_PULL_UP;
    gpio_init_struct.gpio_pins = GPIO_PINS_4;
    gpio_init(GPIOA, &gpio_init_struct);
    SpinDelayUsPrecision(12);

    memset(fm_res[0], 0, sizeof(fm_res[0]));
    for (fm_k = 0; fm_k < 33; ++fm_k) {         // 32 个数据时钟 + 1 个归位时钟
        gpio_bits_reset(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);               // t7: 下降沿后数据有效
        if (fm_k < 32 && GpioInputStatus(GPIOA, GPIO_PINS_4)) {
            fm_res[0][fm_k >> 3] |= (uint8_t)(1u << (fm_k & 7));
        }
        gpio_bits_set(GPIOA, GPIO_PINS_11);
        SpinDelayUsPrecision(12);
    }
    fm_ec = fm_res[0][0] & 0x07;
    Dbprintf("Security memory: EC=0x%02x ref=%02x %02x %02x (未认证时参考字节读回 00)\n",
                  fm_ec, fm_res[0][1], fm_res[0][2], fm_res[0][3]);

    // ---- 事务表：第一遍做 PSC 认证 + 复查 + 读原值，第二遍写数据并回读 ----
    for (uint8_t pass = 0; pass < 2; ++pass) {
        fm_n = 0;

        if (pass == 0) {
            // 读保护存储区（34H）：32 个保护位，1 表示对应字节已锁定、不可再改写
            fm_cmd[fm_n][0] = 0x34; fm_cmd[fm_n][1] = 0x00; fm_cmd[fm_n][2] = 0x00;
            fm_kind[fm_n] = 1; fm_nb[fm_n] = 4; fm_pad[fm_n] = 33; fm_exp[fm_n] = 0xFF; ++fm_n;

            if (fm_ec >= 0x04) {
                // PSC 认证 5 步：消耗一个错误计数位 -> 比较 3 个参考字节 -> 清错误计数器
                fm_cmd[fm_n][0] = 0x39; fm_cmd[fm_n][1] = 0x00; fm_cmd[fm_n][2] = (uint8_t)(fm_ec & 0x06);
                fm_kind[fm_n] = 0; fm_exp[fm_n] = 0xFF; ++fm_n;
                fm_cmd[fm_n][0] = 0x33; fm_cmd[fm_n][1] = 0x01; fm_cmd[fm_n][2] = 0xFF;
                fm_kind[fm_n] = 0; fm_exp[fm_n] = 0xFF; ++fm_n;
                fm_cmd[fm_n][0] = 0x33; fm_cmd[fm_n][1] = 0x02; fm_cmd[fm_n][2] = 0xFF;
                fm_kind[fm_n] = 0; fm_exp[fm_n] = 0xFF; ++fm_n;
                fm_cmd[fm_n][0] = 0x33; fm_cmd[fm_n][1] = 0x03; fm_cmd[fm_n][2] = 0xFF;
                fm_kind[fm_n] = 0; fm_exp[fm_n] = 0xFF; ++fm_n;
                fm_cmd[fm_n][0] = 0x39; fm_cmd[fm_n][1] = 0x00; fm_cmd[fm_n][2] = 0xFF;
                fm_kind[fm_n] = 0; fm_exp[fm_n] = 0xFF; ++fm_n;
            } else {
                Dbprintf("PSC verify skipped: error counter nearly exhausted (EC=0x%02x)\n", fm_ec);
            }

            // 复查安全存储区：EC 回到 0x07 说明认证成功
            fm_cmd[fm_n][0] = 0x31; fm_cmd[fm_n][1] = 0x00; fm_cmd[fm_n][2] = 0x00;
            fm_kind[fm_n] = 1; fm_nb[fm_n] = 4; fm_pad[fm_n] = 33; fm_exp[fm_n] = 0xFF; ++fm_n;

            // 读主存储区 [0x20] 原值（手册要求改数据前必须先读），m=(256-32)*8+1
            fm_cmd[fm_n][0] = 0x30; fm_cmd[fm_n][1] = 0x20; fm_cmd[fm_n][2] = 0x00;
            fm_kind[fm_n] = 1; fm_nb[fm_n] = 1; fm_pad[fm_n] = 1793; fm_exp[fm_n] = 0xFF; ++fm_n;
        } else {
            // 写 0x5A / 0xA5 / 原值，每次写完立即回读校验
            fm_pat[0] = 0x5A;
            fm_pat[1] = 0xA5;
            fm_pat[2] = fm_old;
            for (uint8_t p = 0; p < 3; ++p) {
                fm_cmd[fm_n][0] = 0x38; fm_cmd[fm_n][1] = 0x20; fm_cmd[fm_n][2] = fm_pat[p];
                fm_kind[fm_n] = 0; fm_exp[fm_n] = 0xFF; ++fm_n;

                fm_cmd[fm_n][0] = 0x30; fm_cmd[fm_n][1] = 0x20; fm_cmd[fm_n][2] = 0x00;
                fm_kind[fm_n] = 1; fm_nb[fm_n] = 1; fm_pad[fm_n] = 1793; fm_exp[fm_n] = fm_pat[p]; ++fm_n;
            }
        }

        for (uint8_t i = 0; i < fm_n; ++i) {
            // ---- 发送 3 字节命令 ----
            gpio_init_struct.gpio_mode = GPIO_MODE_OUTPUT;
            gpio_init_struct.gpio_out_type = GPIO_OUTPUT_OPEN_DRAIN;
            gpio_init_struct.gpio_pull = GPIO_PULL_UP;
            gpio_init_struct.gpio_pins = GPIO_PINS_4;
            gpio_init(GPIOA, &gpio_init_struct);
            gpio_bits_set(GPIOA, GPIO_PINS_4);
            gpio_bits_reset(GPIOA, GPIO_PINS_11);
            SpinDelayUsPrecision(12);               // t1
            gpio_bits_set(GPIOA, GPIO_PINS_11);
            SpinDelayUsPrecision(12);
            gpio_bits_reset(GPIOA, GPIO_PINS_4);    // START
            SpinDelayUsPrecision(12);               // t3
            gpio_bits_reset(GPIOA, GPIO_PINS_11);
            SpinDelayUsPrecision(12);

            for (uint8_t bi = 0; bi < 3; ++bi) {
                for (uint8_t bit = 0; bit < 8; ++bit) {
                    if ((fm_cmd[i][bi] >> bit) & 1u) {
                        gpio_bits_set(GPIOA, GPIO_PINS_4);
                    } else {
                        gpio_bits_reset(GPIOA, GPIO_PINS_4);
                    }
                    SpinDelayUsPrecision(12);       // t4
                    gpio_bits_set(GPIOA, GPIO_PINS_11);
                    SpinDelayUsPrecision(12);
                    gpio_bits_reset(GPIOA, GPIO_PINS_11);
                    SpinDelayUsPrecision(12);
                }
            }

            if (fm_extra_clk) {                     // 可选：再多一个时钟
                gpio_bits_set(GPIOA, GPIO_PINS_11);
                SpinDelayUsPrecision(12);
                gpio_bits_reset(GPIOA, GPIO_PINS_11);
                SpinDelayUsPrecision(12);
            }
            gpio_bits_reset(GPIOA, GPIO_PINS_4);    // CLK 低时先拉低 I/O
            SpinDelayUsPrecision(12);               // t5
            gpio_bits_set(GPIOA, GPIO_PINS_11);      // 附加时钟（第 25 个）
            SpinDelayUsPrecision(12);
            gpio_bits_set(GPIOA, GPIO_PINS_4);      // STOP：CLK 高时 I/O 上升
            SpinDelayUsPrecision(12);               // t6
            gpio_bits_reset(GPIOA, GPIO_PINS_11);
            SpinDelayUsPrecision(12);

            // ---- 切回输入接收应答 ----
            gpio_init_struct.gpio_mode = GPIO_MODE_INPUT;
            gpio_init_struct.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
            gpio_init_struct.gpio_pull = GPIO_PULL_UP;
            gpio_init_struct.gpio_pins = GPIO_PINS_4;
            gpio_init(GPIOA, &gpio_init_struct);
            SpinDelayUsPrecision(12);

            memset(fm_res[i], 0, sizeof(fm_res[i]));
            fm_low_seen = false;
            fm_done = false;

            if (fm_kind[i] == 0) {
                // processing：卡片先把 I/O 拉低，处理完释放成高阻 Z
                for (fm_k = 0; fm_k < 1200; ++fm_k) {
                    gpio_bits_set(GPIOA, GPIO_PINS_11);
                    SpinDelayUsPrecision(12);
                    if (!GpioInputStatus(GPIOA, GPIO_PINS_4)) {
                        fm_low_seen = true;
                    }
                    gpio_bits_reset(GPIOA, GPIO_PINS_11);
                    SpinDelayUsPrecision(12);
                    if (fm_low_seen && GpioInputStatus(GPIOA, GPIO_PINS_4)) {
                        fm_done = true;
                        break;
                    }
                }
                Dbprintf("[%u] cmd %02x %02x %02x -> processing %s "
                              "(I/O %s, %u clocks)\n",
                              i, fm_cmd[i][0], fm_cmd[i][1], fm_cmd[i][2],
                              fm_done ? "done" : "TIMEOUT",
                              fm_low_seen ? "pulled low" : "stayed high - command REJECTED",
                              (unsigned)fm_k);
            } else {
                // outgoing data：第 k 个下降沿后第 k 个 bit 有效，采够后继续补时钟把卡片送回命令模式
                for (fm_k = 0; fm_k < fm_pad[i]; ++fm_k) {
                    gpio_bits_reset(GPIOA, GPIO_PINS_11);
                    SpinDelayUsPrecision(12);       // t7
                    if (fm_k < (uint16_t)fm_nb[i] * 8 && GpioInputStatus(GPIOA, GPIO_PINS_4)) {
                        fm_res[i][fm_k >> 3] |= (uint8_t)(1u << (fm_k & 7));
                    }
                    gpio_bits_set(GPIOA, GPIO_PINS_11);
                    SpinDelayUsPrecision(12);
                }

                if (fm_cmd[i][0] == 0x31) {
                    Dbprintf("[%u] cmd %02x %02x %02x -> EC=0x%02x ref=%02x %02x %02x -> %s\n",
                                  i, fm_cmd[i][0], fm_cmd[i][1], fm_cmd[i][2],
                                  fm_res[i][0] & 0x07, fm_res[i][1], fm_res[i][2], fm_res[i][3],
                                  ((fm_res[i][0] & 0x07) == 0x07) ? "PSC verified" : "PSC NOT verified");
                } else if (fm_cmd[i][0] == 0x34) {
                    Dbprintf("[%u] protection memory: %02x %02x %02x %02x "
                                  "(bit=1 表示该字节已锁定)\n",
                                  i, fm_res[i][0], fm_res[i][1], fm_res[i][2], fm_res[i][3]);
                } else if (pass == 0) {
                    // 第一遍：只记录原值，不做比较
                    fm_old = fm_res[i][0];
                    Dbprintf("[%u] cmd %02x %02x %02x -> original [0x20]=0x%02x\n",
                                  i, fm_cmd[i][0], fm_cmd[i][1], fm_cmd[i][2], fm_res[i][0]);
                } else {
                    Dbprintf("[%u] cmd %02x %02x %02x -> write 0x%02x, readback 0x%02x -> %s\n",
                                  i, fm_cmd[i][0], fm_cmd[i][1], fm_cmd[i][2],
                                  fm_exp[i], fm_res[i][0],
                                  (fm_res[i][0] == fm_exp[i]) ? "PASS" : "FAIL");
                }
            }
        }
    }

    data[0] = 0;
    ret = SmartCard_HwTestCtrlWrite(0x02, data[0]);
    Dbprintf("Deactivate synchronous card: %s\n", ret ? "success" : "failed");
    SmartCard_HwClose();
    if (atr_len > sizeof(card.atr)) {
        atr_len = sizeof(card.atr);
    }
    card.atr_len = atr_len;
    memcpy(card.atr, atr, atr_len);
    reply_ng(CMD_SMART_ATR, atr_len ? PM3_SUCCESS : PM3_ETIMEOUT,
             (uint8_t *)&card, sizeof(card));
}
