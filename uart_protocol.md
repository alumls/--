# OpenMV → ESP32 通信接口说明（v3）

> 视觉节点：OpenMV4 Cam H7 Plus  
> 接收端：ESP32（或任意 3.3 V 单片机）  
> 本文只讲**通信协议**，不讲识别算法。协议版本：**v3**

---

## 1. 电气与接线

| 项目 | 值 |
|---|---|
| 接口 | UART3 |
| 波特率 | **115200**，8 数据位，无校验，1 停止位（8N1） |
| 电平 | 3.3 V（两板都是 3.3 V，直接连，**不要接 5 V**） |
| 帧率 | 约 20 fps（每帧一行文本） |

| OpenMV 引脚 | 接到 ESP32 |
|---|---|
| `P4`（UART3 TX） | ESP32 **RX** |
| `P5`（UART3 RX） | ESP32 TX（可选，本协议目前只单向发送，可只接 TX） |
| `GND` | **GND（必须共地，否则收不到）** |

---

## 2. 帧格式

每帧一行 ASCII 文本，以 `\n` 结尾（`$` 开头、`*` 校验结尾）：

```text
$BPV,3,M,<seq>,<x_mm>,<y_mm>,<vx>,<vy>,<valid>,<fps>,<age_ms>,<ts_ms>*<xor>\n
```

真实的例子（可直接拿去做单元测试）：

```text
$BPV,3,M,42,12.3,-45.6,60.0,40.0,1,20.5,12,123456*14
```

按逗号切分后是 **12 个字段**（`*14` 之前的部分）：

| # | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `BPV` | 字符串 | 固定协议名 |
| 1 | `3` | 整数 | 协议版本。**v2 只有 10 个字段，已废弃**，收到 v2 请丢弃 |
| 2 | `M` | 字符串 | 单位标记，`M` = 毫米 / 毫米每秒 |
| 3 | `seq` | 整数 0~9999 | 序号，递增回绕，用于丢帧检测 |
| 4 | `x_mm` | 浮点 | 球心 x 坐标，mm，1 位小数 |
| 5 | `y_mm` | 浮点 | 球心 y 坐标，mm，1 位小数 |
| 6 | `vx` | 浮点 | x 方向速度，**mm/s**，1 位小数 |
| 7 | `vy` | 浮点 | y 方向速度，**mm/s**，1 位小数 |
| 8 | `valid` | 0 / 1 | 1 = 本帧数据可用；0 = 不可用（见 §5） |
| 9 | `fps` | 浮点 | OpenMV 最近 1 秒的识别帧率 |
| 10 | `age_ms` | 整数 | 从采集到发送的延迟，ms |
| 11 | `ts_ms` | 整数 | OpenMV 上电后的毫秒时间戳（采集时刻） |
| 12 | `xor` | 2 位大写十六进制 | 校验和，见 §4 |

---

## 3. 坐标定义（**最容易接错的地方**）

- 原点：**平台中心**；
- 单位：mm；
- **+x**：面向平台时的右手方向（画面右侧为正）；
- **+y**：从**远端**（远离操作者）指向**近端**（靠近操作者）；
- 有效范围：`|x| ≤ 90`、`|y| ≤ 90`（正方形），超出范围 `valid` 会是 0；
- 速度 `vx/vy` 的正负与坐标轴一致，大小 `hypot(vx, vy)`，方向 `atan2(vy, vx)`（度，+x 为 0°）。

### 30 秒自检方向

上电跑起来后：

1. 球放**平台右侧** → `x_mm` 应为**正**；
2. 球放**靠近你的一侧** → `y_mm` 应为**正**；
3. 把球往右推 → `vx` 应为正；往自己这边推 → `vy` 为正。

如果方向反了，**不要在自己代码里乘 -1**，联系视觉端确认坐标定义（两边改一处才不会互相打架）。

---

## 4. 校验和

`xor` = `$` 和 `*` 之间**所有字符**逐字节异或，取低 8 位，输出两位大写十六进制。

```text
$BPV,3,M,42,12.3,-45.6,60.0,40.0,1,20.5,12,123456*14
 └──────────── 参与异或的部分 ────────────────────┘
```

`'B'^'P'^'V'^','^'3'^...` 的结果是 `0x14`。

---

## 5. `valid` 的含义与丢帧处理

`valid = 1`：本帧 `x/y/vx/vy` 可用。  
`valid = 0`：球丢了 / 出界 / 未标定。此时 `x/y/vx/vy` 全部为 `0.0`，**不要使用**。

接收端建议：

1. `valid = 1` → 使用该帧数据；
2. `valid = 0` 或 **超过 200 ms 没有收到新帧** → 保持上一目标，或让平台回中；
3. 用 `seq` 判断丢帧（不连续说明有丢包，一般无害）；
4. 想做延迟补偿：用 `vx/vy` 和 `age_ms` 外推，
   `x_est = x + vx * age_ms / 1000`（单位一致，mm 与 mm/s）。

---

## 6. ESP32 参考代码（可直接用）

```cpp
#include <string.h>
#include <stdlib.h>

typedef struct {
    uint16_t seq;
    float    x_mm, y_mm;
    float    vx, vy;
    uint8_t  valid;
    float    fps;
    uint16_t age_ms;
    uint32_t ts_ms;
    uint32_t rx_millis;   // 收到这帧的本地时间
} ball_frame_t;

static inline uint16_t hex2(const char *s) {
    uint16_t v = 0;
    for (int i = 0; i < 2; i++) {
        char c = s[i];
        v <<= 4;
        if (c >= '0' && c <= '9')      v |= (c - '0');
        else if (c >= 'A' && c <= 'F') v |= (c - 'A' + 10);
        else if (c >= 'a' && c <= 'f') v |= (c - 'a' + 10);
        else return 0xFFFF;
    }
    return v;
}

// 解析一行（可带 \r\n）。成功返回 1。
// buf 会被就地修改（按逗号切成 C 字符串）。
int ball_parse(char *buf, ball_frame_t *out) {
    size_t len = strlen(buf);
    while (len && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) buf[--len] = '\0';
    if (len < 10 || buf[0] != '$') return 0;

    char *star = strrchr(buf, '*');
    if (!star || strlen(star) != 3) return 0;         // "*XX"
    uint16_t given = hex2(star + 1);
    if (given == 0xFFFF) return 0;

    uint8_t xr = 0;                                   // $ 与 * 之间异或
    for (char *p = buf + 1; p < star; p++) xr ^= (uint8_t)*p;
    if (xr != (uint8_t)given) return 0;

    *star = '\0';                                     // 截断校验部分
    char *f[12];
    int n = 0;
    char *p = buf + 1;                                // 跳过 '$'
    f[n++] = p;
    for (; *p; p++) {
        if (*p == ',') {
            if (n >= 12) return 0;                    // 字段过多
            *p = '\0';
            f[n++] = p + 1;
        }
    }
    if (n != 12) return 0;
    if (strcmp(f[0], "BPV") != 0 || strcmp(f[1], "3") != 0 || strcmp(f[2], "M") != 0) return 0;

    out->seq     = (uint16_t)atoi(f[3]);
    out->x_mm    = atof(f[4]);
    out->y_mm    = atof(f[5]);
    out->vx      = atof(f[6]);
    out->vy      = atof(f[7]);
    out->valid   = (uint8_t)atoi(f[8]);
    out->fps     = atof(f[9]);
    out->age_ms  = (uint16_t)atoi(f[10]);
    out->ts_ms   = (uint32_t)strtoul(f[11], NULL, 10);
    out->rx_millis = millis();
    return 1;
}
```

典型使用（放在 `loop()` 或低优先级任务里）：

```cpp
static char line[128];
static int  li = 0;
static uint32_t last_ok = 0;
ball_frame_t f;

void poll_uart() {
    while (Serial2.available()) {
        char c = Serial2.read();
        if (c == '\n') {
            line[li] = '\0';
            if (li > 0 && ball_parse(line, &f)) {
                last_ok = millis();
                // 这里用 f.x_mm / f.y_mm / f.vx / f.vy / f.valid
            }
            li = 0;
        } else if (li < (int)sizeof(line) - 1) {
            line[li++] = c;
        } else {
            li = 0;              // 超长行，丢弃重来
        }
    }
    if (millis() - last_ok > 200) {
        // 200 ms 没新帧：保持上一目标或回中
    }
}
```

注意：

- **串口接收放 `loop()` 或低优先级任务**，不要放进控制中断；
- 解析用 `strtok`/`strrchr` 前确认缓冲区以 `\0` 结尾；
- ESP32 的调试日志走 USB Serial，不要和 UART2 混用；
- `atof` 受 locale 影响，ESP32 Arduino 默认是 `C` locale，没问题。

---

## 7. 测试向量（写解析器时先跑这四条）

| # | 完整帧 | 期望 |
|---|---|---|
| 1 | `$BPV,3,M,42,12.3,-45.6,60.0,40.0,1,20.5,12,123456*14` | x=12.3 y=-45.6 vx=60.0 vy=40.0 valid=1 seq=42 |
| 2 | `$BPV,3,M,7,0.0,0.0,0.0,0.0,1,21.0,8,5000*30` | x=0 y=0 valid=1 seq=7 |
| 3 | `$BPV,3,M,8,0.0,0.0,0.0,0.0,0,21.0,9,5033*3F` | valid=0（数据不可用） |
| 4 | `$BPV,3,M,9999,-88.5,76.2,-12.5,3.0,1,19.8,15,987654*0F` | 负坐标、seq 回绕前 |

以下应该被**拒绝**（返回 0）：

- 校验和改错的任意一帧；
- `$BPV,2,M,...`（旧版本，10 个字段）；
- 字段数不是 12 的行。

---

## 8. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 完全收不到 | 没共地 / P4 接到了 TX / 波特率不对 | 检查 GND、P4→ESP32 RX、115200 |
| 收到乱码 | 波特率或电平不对 | 确认 8N1、3.3 V |
| 全是校验错 | 线太长/干扰，或串口读到了调试日志 | 缩短线、共地、确认没把 USB 日志混进 UART2 |
| `valid` 一直是 0 | 视觉端未标定或球出界 | 让视觉端确认标定与 `PLATFORM` 范围 |
| 坐标方向反了 | 坐标系约定不一致 | 按 §3 自检，**联系视觉端统一改**，不要在接收端自行取反 |
