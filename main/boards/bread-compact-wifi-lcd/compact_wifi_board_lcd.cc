#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_common.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#if defined(LCD_TYPE_GC9A01_SERIAL)
#include "esp_lcd_gc9a01.h"
static const gc9a01_lcd_init_cmd_t gc9107_lcd_init_cmds[] = {
    //  {cmd, { data }, data_size, delay_ms}
    {0xfe, (uint8_t[]){0x00}, 0, 0},
    {0xef, (uint8_t[]){0x00}, 0, 0},
    {0xb0, (uint8_t[]){0xc0}, 1, 0},
    {0xb1, (uint8_t[]){0x80}, 1, 0},
    {0xb2, (uint8_t[]){0x27}, 1, 0},
    {0xb3, (uint8_t[]){0x13}, 1, 0},
    {0xb6, (uint8_t[]){0x19}, 1, 0},
    {0xb7, (uint8_t[]){0x05}, 1, 0},
    {0xac, (uint8_t[]){0xc8}, 1, 0},
    {0xab, (uint8_t[]){0x0f}, 1, 0},
    {0x3a, (uint8_t[]){0x05}, 1, 0},
    {0xb4, (uint8_t[]){0x04}, 1, 0},
    {0xa8, (uint8_t[]){0x08}, 1, 0},
    {0xb8, (uint8_t[]){0x08}, 1, 0},
    {0xea, (uint8_t[]){0x02}, 1, 0},
    {0xe8, (uint8_t[]){0x2A}, 1, 0},
    {0xe9, (uint8_t[]){0x47}, 1, 0},
    {0xe7, (uint8_t[]){0x5f}, 1, 0},
    {0xc6, (uint8_t[]){0x21}, 1, 0},
    {0xc7, (uint8_t[]){0x15}, 1, 0},
    {0xf0,
    (uint8_t[]){0x1D, 0x38, 0x09, 0x4D, 0x92, 0x2F, 0x35, 0x52, 0x1E, 0x0C,
                0x04, 0x12, 0x14, 0x1f},
    14, 0},
    {0xf1,
    (uint8_t[]){0x16, 0x40, 0x1C, 0x54, 0xA9, 0x2D, 0x2E, 0x56, 0x10, 0x0D,
                0x0C, 0x1A, 0x14, 0x1E},
    14, 0},
    {0xf4, (uint8_t[]){0x00, 0x00, 0xFF}, 3, 0},
    {0xba, (uint8_t[]){0xFF, 0xFF}, 2, 0},
};
#endif
 
#define TAG "CompactWifiBoardLCD"

class CompactWifiBoardLCD : public WifiBoard {
private:
 
    Button boot_button_;
    LcdDisplay* display_;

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
        // 液晶屏控制IO初始化
        ESP_LOGD(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGD(TAG, "Install LCD driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#elif defined(LCD_TYPE_GC9A01_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(panel_io, &panel_config, &panel));
        gc9a01_vendor_config_t gc9107_vendor_config = {
            .init_cmds = gc9107_lcd_init_cmds,
            .init_cmds_size = sizeof(gc9107_lcd_init_cmds) / sizeof(gc9a01_lcd_init_cmd_t),
        };        
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        
        esp_lcd_panel_reset(panel);

        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
#ifdef  LCD_TYPE_GC9A01_SERIAL
        panel_config.vendor_config = &gc9107_vendor_config;
#endif
        display_ = new SpiLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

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

    LampController* lamp_ = nullptr;
    std::string posture_state_ = "OK";
    std::atomic<bool> alarm_running_{false};

    void SendToCam(const char* msg) {
        uart_write_bytes(CAM_UART_NUM, msg, std::strlen(msg));
    }

    static void WakeUpAlarmTask(void* arg) {
        auto* self = static_cast<CompactWifiBoardLCD*>(arg);
        auto& audio_svc = Application::GetInstance().GetAudioService();
        for (int w = 0; w < 20 && !audio_svc.IsIdle(); w++) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        auto* codec = self->GetAudioCodec();
        if (codec) {
            if (!codec->output_enabled()) {
                codec->EnableOutput(true);
            }
            const int sr = codec->output_sample_rate() > 0 ? codec->output_sample_rate() : 24000;
            const int chunk_samples = 480; // 20ms @ 24kHz
            const double two_pi = 6.283185307179586;

            // Phat coi bao thuc da tan so (880 Hz <-> 1320 Hz) trong ~2.4 giay
            for (int cycle = 0; cycle < 6; cycle++) {
                double freq = (cycle % 2 == 0) ? 880.0 : 1320.0;
                int total_chunks = 10; // 200ms moi not
                for (int c = 0; c < total_chunks; c++) {
                    std::vector<int16_t> pcm(chunk_samples);
                    for (int i = 0; i < chunk_samples; i++) {
                        double t = static_cast<double>(c * chunk_samples + i) / sr;
                        pcm[i] = static_cast<int16_t>(14000.0 * std::sin(two_pi * freq * t));
                    }
                    codec->OutputData(pcm);
                }
                vTaskDelay(pdMS_TO_TICKS(60));
            }
        }
        self->alarm_running_ = false;
        vTaskDelete(nullptr);
    }

    void TriggerWakeUpAlarm() {
        bool expected = false;
        if (alarm_running_.compare_exchange_strong(expected, true)) {
            xTaskCreate(WakeUpAlarmTask, "lumi_alarm", 4096, this, 5, nullptr);
        }
    }

    void HandleCamMessage(const std::string& line, int64_t& last_alert_us) {
        if (line == "CMD:LAMP_ON") {
            Application::GetInstance().Schedule([this]() {
                if (lamp_) lamp_->SetPower(true, false);
            });
            return;
        }
        if (line == "CMD:LAMP_OFF") {
            Application::GetInstance().Schedule([this]() {
                if (lamp_) lamp_->SetPower(false, false);
            });
            return;
        }
        if (line == "CMD:ALARM") {
            Application::GetInstance().Schedule([this]() {
                Application::GetInstance().Alert("Test loa", "Kiểm tra còi báo thức LumiAI!", "warning", "");
                TriggerWakeUpAlarm();
            });
            return;
        }

        if (line.rfind("POSTURE:", 0) != 0) {
            return;
        }
        std::string payload = line.substr(8);
        int64_t now_us = esp_timer_get_time();

        if (payload == "BAD") {
            bool cooldown_ok = (now_us - last_alert_us >= 10LL * 1000 * 1000);
            if (posture_state_ != "BAD" || cooldown_ok) {
                last_alert_us = now_us;
                Application::GetInstance().Schedule([]() {
                    auto& app = Application::GetInstance();
#ifdef USE_CUSTOM_POSTURE_VOICE
                    app.Alert("Nhắc tư thế", "Bạn đang ngồi sai tư thế!", "warning",
                              Lang::Sounds::OGG_POSTURE_WARN);
#else
                    app.Alert("Nhắc tư thế", "Bạn đang ngồi sai tư thế!", "warning",
                              Lang::Sounds::OGG_EXCLAMATION);
#endif
                });
            }
            posture_state_ = "BAD";
        } else if (payload.rfind("SLEEP_WARN:", 0) == 0) {
            std::string count_str = payload.substr(11);
            last_alert_us = now_us;
            Application::GetInstance().Schedule([count_str]() {
                static std::string msg;
                msg = "Phát hiện ngủ gục (lần " + count_str + "/3)!";
                Application::GetInstance().Alert("Nhắc ngủ gục", msg.c_str(), "warning",
                                                  Lang::Sounds::OGG_VIBRATION);
            });
            posture_state_ = "SLEEP_WARN";
        } else if (payload == "SLEEP_ALARM") {
            last_alert_us = now_us;
            Application::GetInstance().Schedule([this]() {
                Application::GetInstance().Alert("BÁO THỨC!",
                                                  "Ngủ gục quá 3 lần! Hãy ngồi dậy học!",
                                                  "warning", "");
                TriggerWakeUpAlarm();
            });
            posture_state_ = "SLEEP_ALARM";
        } else if (payload == "OK") {
            if (posture_state_ != "OK") {
                Application::GetInstance().Schedule([]() {
                    Application::GetInstance().DismissAlert();
                });
            }
            posture_state_ = "OK";
        }
    }

    static void CamUartTask(void* arg) {
        auto* self = static_cast<CompactWifiBoardLCD*>(arg);
        uint8_t rx_buf[128];
        std::string rx_line;
        int64_t last_alert_us = 0;

        while (true) {
            int len = uart_read_bytes(CAM_UART_NUM, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(100));
            for (int i = 0; i < len; i++) {
                char c = static_cast<char>(rx_buf[i]);
                if (c == '\n') {
                    while (!rx_line.empty() && rx_line.back() == '\r') {
                        rx_line.pop_back();
                    }
                    if (!rx_line.empty()) {
                        self->HandleCamMessage(rx_line, last_alert_us);
                        rx_line.clear();
                    }
                } else if (rx_line.size() < 96) {
                    rx_line.push_back(c);
                }
            }
        }
    }

    void InitializeCamUart() {
        uart_config_t uart_cfg = {
            .baud_rate = CAM_UART_BAUD_RATE,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };
        ESP_ERROR_CHECK(uart_driver_install(CAM_UART_NUM, 1024, 256, 0, nullptr, 0));
        ESP_ERROR_CHECK(uart_param_config(CAM_UART_NUM, &uart_cfg));
        ESP_ERROR_CHECK(uart_set_pin(CAM_UART_NUM, CAM_UART_TX_PIN, CAM_UART_RX_PIN,
                                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

        xTaskCreate(CamUartTask, "cam_uart", 4096, this, 4, nullptr);
    }

    // 物联网初始化，添加对 AI 可见设备
    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        lamp_ = &lamp;
        lamp_->OnPowerChanged([this](bool on) {
            SendToCam(on ? "LAMP:1\n" : "LAMP:0\n");
        });

        auto& mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.posture.get_status",
                           "Get current student sitting posture status from ESP32-S3-CAM",
                           PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
                               return std::string("{\"posture\": \"") + posture_state_ + "\"}";
                           });
    }

public:
    CompactWifiBoardLCD() :
        boot_button_(BOOT_BUTTON_GPIO) {
        InitializeSpi();
        InitializeLcdDisplay();
        InitializeButtons();
        InitializeTools();
        InitializeCamUart();
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            GetBacklight()->RestoreBrightness();
        }
        
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (DISPLAY_BACKLIGHT_PIN != GPIO_NUM_NC) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

DECLARE_BOARD(CompactWifiBoardLCD);
