/*
 * MLX90640 -> 串口 转发固件   (ESP32 优先)
 *
 * 依赖库（已装好，不用 Arcada）:
 *   Adafruit MLX90640  1.1.2
 *   Adafruit BusIO
 *   Adafruit_Sensor
 *
 * 接线:
 *   MLX90640 SDA -> MCU SDA      (模块自带上拉就不用外接；没带就 4.7k 到 3.3V)
 *   MLX90640 SCL -> MCU SCL
 *   MLX90640 VDD -> 3.3V         <<< 不要接 5V
 *   MLX90640 GND -> GND
 *
 * ESP32 默认 I2C 引脚: SDA=21  SCL=22
 *   如果你接在别的脚，改下面 SDA_PIN / SCL_PIN
 *
 * 协议: 每帧 782 字节，小端
 *   0   2  magic 0x5A 0xA5
 *   2   1  version = 1
 *   3   1  flags  bit0=有效
 *   4   2  seq
 *   6   2  Ta    int16, 0.01C   (传感器环境温度)
 *   8   2  Tmax  int16, 0.01C
 *  10   1  peak_row 0..23
 *  11   1  peak_col 0..31
 *  12 768  像素 uint8, q = (T + 20) * 2
 * 780   2  CRC16-CCITT (覆盖 0..779)
 *
 * 上位机: nav_demo/scripts/thermal.py
 */

#include <Wire.h>
#include <Adafruit_MLX90640.h>
#include <math.h>
#include <string.h>

#define BAUD        460800
#define I2C_CLOCK   100000   // 实测该模块跑不了 400k，100k 正常
#define SDA_PIN     21
#define SCL_PIN     22
#define USE_CUSTOM_I2C_PINS 0     // 用默认引脚就保持 0

// 1 = 串口打文本（台面上单独接电脑验证用）
// 0 = 打二进制帧（接车上跑正式流程用）
#define ASCII_DEBUG 0

Adafruit_MLX90640 mlx;
static float   frame[768];
static uint8_t pkt[782];
static uint16_t seq = 0;
static uint32_t n_ok = 0, n_fail = 0;

static inline uint8_t q8(float t) {
  long q = lroundf((t + 20.0f) * 2.0f);
  if (q < 0)   q = 0;
  if (q > 255) q = 255;
  return (uint8_t)q;
}

static uint16_t crc16(const uint8_t *d, uint16_t n) {
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < n; i++) {
    crc ^= ((uint16_t)d[i] << 8);
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
    }
  }
  return crc;
}

// Ta 异常时（NAN 或离谱值）用帧中位数兜底
static float median_temp(const float *f) {
  static uint16_t hist[256];
  memset(hist, 0, sizeof(hist));
  for (int i = 0; i < 768; i++) hist[q8(f[i])]++;
  uint16_t acc = 0;
  for (int i = 0; i < 256; i++) {
    acc += hist[i];
    if (acc >= 768 / 2) return (float)i * 0.5f - 20.0f;
  }
  return 25.0f;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; }

static bool sensor_begin() {
#if USE_CUSTOM_I2C_PINS
  Wire.begin(SDA_PIN, SCL_PIN);
#else
  Wire.begin();
#endif
  Wire.setClock(I2C_CLOCK);
  Wire.setTimeOut(50);        // 读失败快速返回，别卡几十秒
  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) return false;
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX90640_1_HZ);   // 100kHz 读一帧约150ms，必须低于刷新周期，否则 overrun(-8)
  return true;
}

#if ASCII_DEBUG
static void print_ascii(float ta, bool valid) {
  int peak = 0;
  for (int i = 1; i < 768; i++) if (frame[i] > frame[peak]) peak = i;
  Serial.printf("# TA=%.2f TMAX=%.2f ROW=%d COL=%d VALID=%d\n",
                ta, frame[peak], peak / 32, peak % 32, valid);
  static uint8_t tick = 0;
  if (++tick < 16) return;
  tick = 0;
  Serial.println("# ---- 24x32 (C) ----");
  Serial.print("#     ");
  for (int c = 0; c < 32; c += 4) Serial.printf("%4d", c);
  Serial.println();
  for (int r = 0; r < 24; r++) {
    Serial.printf("# r%-2d ", r);
    for (int c = 0; c < 32; c++) Serial.printf("%3d", (int)lroundf(frame[r * 32 + c]));
    Serial.println();
  }
  Serial.println("# -------------------");
}
#endif

static void send_frame(float ta, bool valid) {
  int peak = 0;
  for (int i = 1; i < 768; i++) if (frame[i] > frame[peak]) peak = i;

  pkt[0] = 0x5A;
  pkt[1] = 0xA5;
  pkt[2] = 1;
  pkt[3] = valid ? 0x01 : 0x00;
  put16(pkt + 4, seq++);
  put16(pkt + 6, (uint16_t)(int16_t)lroundf(ta * 100.0f));
  put16(pkt + 8, (uint16_t)(int16_t)lroundf(frame[peak] * 100.0f));
  pkt[10] = (uint8_t)(peak / 32);
  pkt[11] = (uint8_t)(peak % 32);
  for (int i = 0; i < 768; i++) pkt[12 + i] = q8(frame[i]);
  put16(pkt + 780, crc16(pkt, 780));
  Serial.write(pkt, 782);
}

void setup() {
  Serial.begin(BAUD);
  delay(300);

  delay(800);            // 车上上电慢，先稳定一下
  uint8_t tries = 0;
  while (!sensor_begin()) {
    Serial.println("# MLX90640 init failed, retry");
    delay(800);
    if (++tries >= 10) {
      Serial.println("# giving up, will keep retrying in loop");
      break;
    }
  }
  if (tries < 10) Serial.println("# MLX90640 ready");

  for (int k = 0; k < 3; k++) {
    Serial.printf("# drop %d begin\n", k);
    int r = mlx.getFrame(frame);
    Serial.printf("# drop %d rc=%d\n", k, r);
    delay(150);
  }
  Serial.println("# setup done");
}

void loop() {
  Serial.print("# L");
  int rc = mlx.getFrame(frame);

  if (rc != 0) {
    n_fail++;
    if (n_fail <= 8 || n_fail % 20 == 0)
      Serial.printf("# getFrame rc=%d (ok=%lu fail=%lu)\n", rc, n_ok, n_fail);
    for (int i = 0; i < 768; i++) frame[i] = 25.0f;
#if ASCII_DEBUG
    print_ascii(25.0f, false);
#else
    send_frame(25.0f, false);
#endif
    // 关键：定期重试初始化。车上上电时序慢，setup 阶段可能还没准备好，
    // 这里给后续恢复的机会（原厂固件每次失败都重试，我精简过头了）。
    delay(200);
    if (n_fail % 8 == 0) {
      Serial.printf("# re-init after %lu fails\n", n_fail);
      if (!sensor_begin()) {
        Serial.println("# re-init failed");
        delay(500);
      } else {
        Serial.println("# re-init OK");
      }
    }
    return;
  }

  n_ok++;
  float ta = mlx.getTa(false);
  if (isnan(ta) || ta < -20.0f || ta > 120.0f) {
    ta = median_temp(frame);
  }
#if ASCII_DEBUG
  print_ascii(ta, true);
#else
  send_frame(ta, true);
#endif
}
