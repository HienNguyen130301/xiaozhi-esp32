// Robot Viet - board cho robot de ban
// Phan cung: ESP32-S3 N16R8 + INMP441 + MAX98357 + GC9A01 tron 1.28" + MPU6050
//            + cam bien cham dien dung (bang dong) + do pin qua cau phan ap
// Tu danh thuc: Hi ESP (doi 14/12/2026, dat trong build.yml)
#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "led/single_led.h"
#include "adc_battery_monitor.h"
#include "lvgl_theme.h"

#include <atomic>
#include <cmath>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_random.h>
#include <string>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/i2c_master.h>
#include <driver/touch_sens.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include "esp_lcd_gc9a01.h"

#define TAG "RobotViet"

// He so khuech dai mic (so nguyen). 1 = giu nguyen.
#ifndef MIC_GAIN
#define MIC_GAIN 1
#endif

// ---------------------------------------------------------------------------
// Codec mic/loa: nhu ban goc, them do am luong mic in ra log moi giay
// (de kiem tra mic thu to hay nho) va he so khuech dai MIC_GAIN.
// ---------------------------------------------------------------------------
class MicMeterCodec : public NoAudioCodecSimplex {
public:
    using NoAudioCodecSimplex::NoAudioCodecSimplex;

protected:
    int Read(int16_t* dest, int samples) override {
        int n = NoAudioCodecSimplex::Read(dest, samples);
        for (int i = 0; i < n; i++) {
            float x = (float)dest[i];
            raw_sum_ += x;
            // Loc thong cao ~20Hz: bo lech DC va u u tan so thap
            float y = x - hp_x_ + 0.992f * hp_y_;
            hp_x_ = x; hp_y_ = y;
            int32_t v = (int32_t)(y * MIC_GAIN);
            v = v > INT16_MAX ? INT16_MAX : (v < -INT16_MAX ? -INT16_MAX : v);
            dest[i] = (int16_t)v;
            int32_t a = v < 0 ? -v : v;
            if (a > peak_) peak_ = a;
            sum_sq_ += (int64_t)v * v;
        }
        count_ += n;
        int64_t now = esp_timer_get_time();
        if (now - last_log_us_ > 1000000 && count_ > 0) {
            float rms = sqrtf((float)sum_sq_ / count_);
            float db = rms > 0 ? 20.0f * log10f(rms / 32767.0f) : -99.0f;
            ESP_LOGI("MicMeter", "peak=%d rms=%.0f (%.1f dBFS) dc=%.0f", (int)peak_, rms, db,
                     raw_sum_ / count_);
            peak_ = 0; sum_sq_ = 0; count_ = 0; raw_sum_ = 0; last_log_us_ = now;
        }
        return n;
    }

private:
    int32_t peak_ = 0;
    int64_t sum_sq_ = 0;
    int count_ = 0;
    int64_t last_log_us_ = 0;
    float raw_sum_ = 0, hp_x_ = 0, hp_y_ = 0;
};

// ---------------------------------------------------------------------------
// MPU6050: doc gia toc, phat hien lac manh va bi nhac len / dat xuong.
// Khong co cam bien thi bo qua, robot van chay binh thuong.
// ---------------------------------------------------------------------------
class Mpu6050 {
public:
    bool Init(i2c_master_bus_handle_t bus, uint8_t addr) {
        if (i2c_master_probe(bus, addr, 100) != ESP_OK) {
            ESP_LOGW(TAG, "Khong thay MPU6050 o 0x%02x - bo qua", addr);
            return false;
        }
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = addr;
        cfg.scl_speed_hz = 400 * 1000;
        if (i2c_master_bus_add_device(bus, &cfg, &dev_) != ESP_OK) {
            return false;
        }
        bool ok = Write(0x6B, 0x00)      // PWR_MGMT_1: danh thuc
               && Write(0x1A, 0x03)      // CONFIG: loc thong thap ~44Hz
               && Write(0x1C, 0x10);     // ACCEL_CONFIG: +-8g
        ok_ = ok;
        return ok;
    }
    bool Ok() const { return ok_; }
    // Tra ve gia toc theo don vi g
    bool ReadAccel(float& x, float& y, float& z) {
        uint8_t reg = 0x3B, buf[6];
        if (i2c_master_transmit_receive(dev_, &reg, 1, buf, 6, 50) != ESP_OK) {
            return false;
        }
        const float k = 1.0f / 4096.0f;  // +-8g
        x = (int16_t)((buf[0] << 8) | buf[1]) * k;
        y = (int16_t)((buf[2] << 8) | buf[3]) * k;
        z = (int16_t)((buf[4] << 8) | buf[5]) * k;
        return true;
    }

private:
    i2c_master_dev_handle_t dev_ = nullptr;
    bool ok_ = false;
    bool Write(uint8_t reg, uint8_t val) {
        uint8_t b[2] = {reg, val};
        return i2c_master_transmit(dev_, b, 2, 50) == ESP_OK;
    }
};

// ---------------------------------------------------------------------------
// Mat robot: 2 mat to thay cho emoji nho mac dinh. Moi cam xuc la mot kieu mat.
// ---------------------------------------------------------------------------
class RobotEyesDisplay : public SpiLcdDisplay {
public:
    using SpiLcdDisplay::SpiLcdDisplay;

    void SetupUI() override {
        SpiLcdDisplay::SetupUI();
        auto* dark = LvglThemeManager::GetInstance().GetTheme("dark");
        if (dark != nullptr) {
            SetTheme(dark);
        }
        DisplayLockGuard lock(this);
        if (emoji_box_ != nullptr) {
            lv_obj_add_flag(emoji_box_, LV_OBJ_FLAG_HIDDEN);
        }
        lv_obj_t* screen = lv_screen_active();
        for (int i = 0; i < 2; i++) {
            eye_[i] = lv_obj_create(screen);
            lv_obj_remove_style_all(eye_[i]);
            lv_obj_set_style_bg_opa(eye_[i], LV_OPA_COVER, 0);
            lv_obj_remove_flag(eye_[i], (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));

            arc_[i] = lv_arc_create(screen);
            lv_obj_set_size(arc_[i], 64, 64);
            lv_obj_remove_style(arc_[i], nullptr, LV_PART_KNOB);
            lv_obj_remove_flag(arc_[i], LV_OBJ_FLAG_CLICKABLE);
            lv_obj_set_style_arc_opa(arc_[i], LV_OPA_TRANSP, LV_PART_INDICATOR);
            lv_obj_set_style_arc_rounded(arc_[i], true, LV_PART_MAIN);
            lv_obj_set_style_bg_opa(arc_[i], LV_OPA_TRANSP, 0);
            lv_obj_set_style_pad_all(arc_[i], 0, 0);

            cheek_[i] = lv_obj_create(screen);
            lv_obj_remove_style_all(cheek_[i]);
            lv_obj_set_size(cheek_[i], 34, 16);
            lv_obj_set_style_radius(cheek_[i], LV_RADIUS_CIRCLE, 0);
            lv_obj_set_style_bg_opa(cheek_[i], LV_OPA_80, 0);
            lv_obj_set_style_bg_color(cheek_[i], lv_color_hex(0xFF6B9A), 0);
            lv_obj_set_pos(cheek_[i], i == 0 ? 38 : 168, 146);
        }
        mouth_ = lv_arc_create(screen);
        lv_obj_set_size(mouth_, 40, 40);
        lv_obj_remove_style(mouth_, nullptr, LV_PART_KNOB);
        lv_obj_remove_flag(mouth_, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_arc_opa(mouth_, LV_OPA_TRANSP, LV_PART_INDICATOR);
        lv_obj_set_style_arc_rounded(mouth_, true, LV_PART_MAIN);
        lv_obj_set_style_arc_width(mouth_, 6, LV_PART_MAIN);
        lv_obj_set_style_arc_color(mouth_, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(mouth_, LV_OPA_TRANSP, 0);
        lv_arc_set_bg_angles(mouth_, 20, 160);
        lv_obj_set_pos(mouth_, 100, 128);

        tear_ = lv_obj_create(screen);
        lv_obj_remove_style_all(tear_);
        lv_obj_set_size(tear_, 10, 22);
        lv_obj_set_style_radius(tear_, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_opa(tear_, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(tear_, lv_color_hex(0x5AC8FA), 0);

        timer_ = lv_timer_create(TimerCb, 33, this);
        Apply("neutral");
    }

    // Mat do AI / he thong dat. Neu robot dang lam nung thi doi lam nung xong moi doi.
    bool SetEmotion(const char* emotion) override {
        DisplayLockGuard lock(this);
        base_emotion_ = emotion != nullptr ? emotion : "neutral";
        if (reaction_until_ms_ == 0) Apply(base_emotion_);
        return true;
    }

    // Phan ung cam bien (vo dau, lac...): hien mat tam thoi roi tra lai mat cu.
    void React(const char* emotion, int ms) {
        DisplayLockGuard lock(this);
        reaction_until_ms_ = esp_timer_get_time() / 1000 + ms;
        Apply(emotion);
    }

private:
    enum Mode { kRect, kArcUp, kArcDown, kCircle };
    lv_obj_t* eye_[2] = {};
    lv_obj_t* arc_[2] = {};
    lv_obj_t* cheek_[2] = {};
    lv_obj_t* mouth_ = nullptr;
    lv_obj_t* tear_ = nullptr;
    lv_timer_t* timer_ = nullptr;
    std::string emotion_;
    std::string base_emotion_ = "neutral";
    int64_t reaction_until_ms_ = 0;
    Mode mode_ = kRect;
    int w_[2] = {46, 46}, h_[2] = {72, 72};
    int dy_ = 0;
    bool blink_ = true, look_ = true, shake_ = false, sway_ = false;
    int64_t next_blink_ms_ = 0, blink_until_ms_ = 0;

    static constexpr int kCx[2] = {75, 165};
    static constexpr int kCy = 108;

    void Show(lv_obj_t* o, bool on) {
        if (o == nullptr) return;
        if (on) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    }

    void Apply(const std::string& e) {
        if (eye_[0] == nullptr) return;   // SetupUI chua chay
        emotion_ = e;
        uint32_t color = 0x00E5FF;
        bool cheeks = false, mouth = false, tear = false;
        mode_ = kRect;
        w_[0] = w_[1] = 46; h_[0] = h_[1] = 72; dy_ = 0;
        blink_ = true; look_ = false; shake_ = false; sway_ = false;

        if (e == "happy" || e == "laughing" || e == "funny" || e == "delicious" || e == "confident") {
            mode_ = kArcUp; mouth = true; cheeks = (e == "laughing" || e == "funny");
            blink_ = false;
        } else if (e == "loving" || e == "kissy") {
            mode_ = kArcUp; color = 0xFF5C8A; cheeks = true; mouth = true; blink_ = false;
        } else if (e == "relaxed" || e == "embarrassed") {
            mode_ = kArcDown; cheeks = true; blink_ = false; sway_ = true;
        } else if (e == "sleepy") {
            w_[0] = w_[1] = 50; h_[0] = h_[1] = 8; dy_ = 14; blink_ = false; sway_ = true;
        } else if (e == "sad" || e == "crying") {
            color = 0x4DA6FF; h_[0] = h_[1] = 48; dy_ = 14; tear = (e == "crying");
        } else if (e == "angry") {
            color = 0xFF3B30; w_[0] = w_[1] = 52; h_[0] = h_[1] = 40; dy_ = 6;
        } else if (e == "surprised" || e == "shocked") {
            mode_ = kCircle; w_[0] = w_[1] = h_[0] = h_[1] = 64; blink_ = false;
            shake_ = (e == "shocked"); color = shake_ ? 0xFFD60A : 0x00E5FF;
        } else if (e == "thinking" || e == "confused") {
            h_[1] = 44; dy_ = -8; look_ = true;
        } else if (e == "winking" || e == "silly" || e == "cool") {
            h_[1] = 10; blink_ = false; mouth = true;
        } else {
            look_ = true;   // neutral va cac cam xuc khac
        }

        for (int i = 0; i < 2; i++) {
            bool arc = (mode_ == kArcUp || mode_ == kArcDown);
            Show(eye_[i], !arc);
            Show(arc_[i], arc);
            Show(cheek_[i], cheeks);
            lv_obj_set_style_bg_color(eye_[i], lv_color_hex(color), 0);
            lv_obj_set_style_radius(eye_[i], mode_ == kCircle ? LV_RADIUS_CIRCLE : 20, 0);
            if (arc) {
                lv_obj_set_style_arc_color(arc_[i], lv_color_hex(color), LV_PART_MAIN);
                lv_obj_set_style_arc_width(arc_[i], mode_ == kArcUp ? 12 : 8, LV_PART_MAIN);
                if (mode_ == kArcUp) lv_arc_set_bg_angles(arc_[i], 200, 340);
                else lv_arc_set_bg_angles(arc_[i], 20, 160);
            }
        }
        Show(mouth_, mouth);
        Show(tear_, tear);
        if (tear) lv_obj_set_pos(tear_, kCx[0] - 5, kCy + 40);
        Tick(true);
    }

    static void TimerCb(lv_timer_t* t) {
        static_cast<RobotEyesDisplay*>(lv_timer_get_user_data(t))->Tick(false);
    }

    void Tick(bool force) {
        if (eye_[0] == nullptr) return;
        int64_t now = esp_timer_get_time() / 1000;
        if (!force && reaction_until_ms_ != 0 && now >= reaction_until_ms_) {
            reaction_until_ms_ = 0;
            Apply(base_emotion_);
            return;
        }
        if (next_blink_ms_ == 0) next_blink_ms_ = now + 3000;
        bool blinking = false;
        if (blink_) {
            if (now >= next_blink_ms_) {
                blink_until_ms_ = now + 130;
                next_blink_ms_ = now + 2500 + (esp_random() % 2500);
            }
            blinking = now < blink_until_ms_;
        }
        int dx = look_ ? (int)(sinf(now / 1500.0f) * 10) : 0;
        int dy = dy_;
        if (shake_) dx += (int)(esp_random() % 7) - 3;
        if (sway_) dy += (int)(sinf(now / 400.0f) * 3);

        for (int i = 0; i < 2; i++) {
            int cx = kCx[i] + dx, cy = kCy + dy;
            if (mode_ == kArcUp || mode_ == kArcDown) {
                lv_obj_set_pos(arc_[i], cx - 32, cy - 22);
            } else {
                int h = blinking ? 6 : h_[i];
                lv_obj_set_size(eye_[i], w_[i], h);
                lv_obj_set_pos(eye_[i], cx - w_[i] / 2, cy - h / 2);
            }
        }
    }
};

class RobotVietBoard : public WifiBoard {
private:
    Button boot_button_;
    RobotEyesDisplay* display_ = nullptr;
    AdcBatteryMonitor* battery_ = nullptr;

    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    Mpu6050 imu_;

    touch_sensor_handle_t touch_sens_ = nullptr;
    touch_channel_handle_t touch_chan_ = nullptr;
    uint32_t touch_baseline_ = 0;

    // Trang thai cam xuc / su kien (de AI doc qua MCP)
    std::atomic<int> pat_count_{0};
    std::atomic<int> shake_count_{0};
    std::atomic<bool> lifted_{false};

    // ---------------- Man hinh ----------------
    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));

        esp_lcd_panel_reset(panel);
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        display_ = new RobotEyesDisplay(panel_io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                        DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
                                        DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    // ---------------- Nut BOOT ----------------
    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    // ---------------- Pin ----------------
    void InitializeBattery() {
        if (!BATTERY_ENABLED) return;   // chua noi pin: khong hien % pin rac
        battery_ = new AdcBatteryMonitor(BATTERY_ADC_UNIT, BATTERY_ADC_CHANNEL,
                                         BATTERY_R_UPPER, BATTERY_R_LOWER, GPIO_NUM_NC);
    }

    // ---------------- MPU6050 ----------------
    void InitializeImu() {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = I2C_NUM_0;
        bus_cfg.sda_io_num = IMU_I2C_SDA_PIN;
        bus_cfg.scl_io_num = IMU_I2C_SCL_PIN;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = 1;
        if (i2c_new_master_bus(&bus_cfg, &i2c_bus_) != ESP_OK) {
            ESP_LOGW(TAG, "Khong tao duoc bus I2C");
            return;
        }
        imu_.Init(i2c_bus_, IMU_I2C_ADDR);
    }

    // ---------------- Cam bien cham ----------------
    void InitializeTouch() {
        touch_sensor_sample_config_t sample_cfg[TOUCH_SAMPLE_CFG_NUM] = {
            TOUCH_SENSOR_V2_DEFAULT_SAMPLE_CONFIG(500, TOUCH_VOLT_LIM_L_0V5, TOUCH_VOLT_LIM_H_2V2)};
        touch_sensor_config_t sens_cfg = TOUCH_SENSOR_DEFAULT_BASIC_CONFIG(1, sample_cfg);
        if (touch_sensor_new_controller(&sens_cfg, &touch_sens_) != ESP_OK) {
            ESP_LOGW(TAG, "Khong khoi tao duoc touch");
            touch_sens_ = nullptr;
            return;
        }
        touch_channel_config_t chan_cfg = {};
        chan_cfg.active_thresh[0] = 2000;
        chan_cfg.charge_speed = TOUCH_CHARGE_SPEED_7;
        chan_cfg.init_charge_volt = TOUCH_INIT_CHARGE_VOLT_DEFAULT;
        if (touch_sensor_new_channel(touch_sens_, HEAD_TOUCH_CHANNEL, &chan_cfg, &touch_chan_) != ESP_OK) {
            ESP_LOGW(TAG, "Khong tao duoc kenh touch %d", HEAD_TOUCH_CHANNEL);
            touch_chan_ = nullptr;
            return;
        }
        touch_sensor_filter_config_t filter_cfg = TOUCH_SENSOR_DEFAULT_FILTER_CONFIG();
        touch_sensor_config_filter(touch_sens_, &filter_cfg);
        touch_sensor_enable(touch_sens_);
        touch_sensor_start_continuous_scanning(touch_sens_);
    }

    // Phan ung: doi mat vai giay o moi trang thai (ranh, dang nghe, dang noi),
    // khong ngat cuoc tro chuyen.
    void React(const char* emotion, int ms) {
        if (display_ != nullptr) display_->React(emotion, ms);
    }

    // Vong lap cam bien: 50 Hz
    static void SensorTask(void* arg) {
        auto* self = static_cast<RobotVietBoard*>(arg);
        float lx = 0, ly = 0, lz = 0;
        bool have_last = false;
        int jerk_hits = 0;
        int64_t jerk_window_start = 0;
        int still_frames = 0;
        bool touching = false;
        int64_t touch_start = 0;
        int calib_frames = 0;
        uint64_t calib_sum = 0;

        while (true) {
            int64_t now = esp_timer_get_time();

            // --- Cham dau ---
            if (self->touch_chan_) {
                uint32_t smooth = 0;
                if (touch_channel_read_data(self->touch_chan_, TOUCH_CHAN_DATA_TYPE_SMOOTH, &smooth) == ESP_OK) {
                    if (calib_frames < 50) {               // 1 giay dau: lay muc nen
                        calib_sum += smooth;
                        if (++calib_frames == 50) self->touch_baseline_ = calib_sum / 50;
                    } else {
                        uint32_t base = self->touch_baseline_;
                        bool active = smooth > base + base / 50;   // tang > 2%
                        if (active && !touching) {
                            touching = true;
                            touch_start = now;
                        } else if (!active && touching) {
                            touching = false;
                            int64_t held_ms = (now - touch_start) / 1000;
                            if (held_ms > 60 && held_ms < 1500) {
                                // Vo nhe: chi lam nung, khong bat che do nghe
                                self->pat_count_++;
                                self->React("loving", 1500);
                            } else if (held_ms >= 1500) {
                                // Xoa dau lau: thu gian
                                self->pat_count_++;
                                self->React("relaxed", 3000);
                            }
                        } else if (!active) {
                            // cap nhat muc nen cham theo nhiet do / do am
                            self->touch_baseline_ = (base * 63 + smooth) / 64;
                        }
                    }
                }
            }

            // --- Gia toc ---
            float x, y, z;
            if (self->imu_.Ok() && self->imu_.ReadAccel(x, y, z)) {
                if (have_last) {
                    float jerk = fabsf(x - lx) + fabsf(y - ly) + fabsf(z - lz);
                    float mag = sqrtf(x * x + y * y + z * z);
                    // Lac manh: nhieu cu giat > 1.2g trong 1 giay
                    if (jerk > 1.2f) {
                        if (now - jerk_window_start > 1000000) {
                            jerk_window_start = now;
                            jerk_hits = 0;
                        }
                        if (++jerk_hits >= 4) {
                            jerk_hits = 0;
                            self->shake_count_++;
                            self->React("shocked", 2000);
                        }
                    }
                    // Bi nhac len: lech khoi 1g ro rang; dat xuong: dung yen ~1g
                    if (fabsf(mag - 1.0f) > 0.25f) {
                        still_frames = 0;
                        if (!self->lifted_) {
                            self->lifted_ = true;
                            self->React("surprised", 1500);
                        }
                    } else if (++still_frames > 100 && self->lifted_) {
                        self->lifted_ = false;                // dung yen 2 giay
                    }
                }
                lx = x; ly = y; lz = z; have_last = true;
            }

            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    // ---------------- Cong cu cho AI (MCP) ----------------
    void InitializeTools() {
        auto& mcp = McpServer::GetInstance();
        mcp.AddTool("self.robot.get_sensors",
            "Doc cam bien cua robot: so lan duoc vo dau, so lan bi lac, dang bi nhac len hay khong, muc pin (%). "
            "Read the robot's body sensors: head pats, shakes, whether it is being held up, battery percent.",
            PropertyList(), [this](const PropertyList&) -> ReturnValue {
                int level = 0; bool charging = false, discharging = false;
                GetBatteryLevel(level, charging, discharging);
                char buf[160];
                snprintf(buf, sizeof(buf),
                         "{\"head_pats\":%d,\"shakes\":%d,\"lifted\":%s,\"battery\":%d,\"imu\":%s,\"touch\":%s}",
                         pat_count_.load(), shake_count_.load(), lifted_.load() ? "true" : "false", level,
                         imu_.Ok() ? "true" : "false", touch_chan_ ? "true" : "false");
                return std::string(buf);
            });

        mcp.AddTool("self.robot.set_face",
            "Doi bieu cam khuon mat tren man hinh trong vai giay. Change the robot's facial expression. "
            "emotion: neutral, happy, laughing, sad, angry, crying, loving, surprised, shocked, thinking, "
            "winking, cool, relaxed, sleepy, silly, confused.",
            PropertyList({Property("emotion", kPropertyTypeString)}),
            [this](const PropertyList& props) -> ReturnValue {
                static std::string e;
                e = props["emotion"].value<std::string>();
                display_->SetEmotion(e.c_str());
                return true;
            });
    }

public:
    RobotVietBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeBattery();
        InitializeImu();
        InitializeTouch();
        InitializeTools();
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
        xTaskCreate(SensorTask, "robot_sensors", 4096, this, 3, nullptr);
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
        static MicMeterCodec audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override { return display_; }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        if (!battery_) return false;
        charging = battery_->IsCharging();
        discharging = battery_->IsDischarging();
        level = battery_->GetBatteryLevel();
        return true;
    }
};

DECLARE_BOARD(RobotVietBoard);
