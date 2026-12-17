#ifndef __LAMP_CONTROLLER_H__
#define __LAMP_CONTROLLER_H__

#include "mcp_server.h"
#include <functional>


class LampController {
private:
    bool power_ = false;
    gpio_num_t gpio_num_;
    std::function<void(bool)> on_power_changed_;

public:
    LampController(gpio_num_t gpio_num) : gpio_num_(gpio_num) {
        if (gpio_num_ == GPIO_NUM_NC) {
            return;
        }

        gpio_config_t config = {
            .pin_bit_mask = (1ULL << gpio_num_),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&config));
        gpio_set_level(gpio_num_, 0);

        auto& mcp_server = McpServer::GetInstance();
        mcp_server.AddTool("self.lamp.get_state", "Get the power state of the lamp", PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
            return power_ ? "{\"power\": true}" : "{\"power\": false}";
        });

        mcp_server.AddTool("self.lamp.turn_on", "Turn on the lamp", PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
            SetPower(true, true);
            return true;
        });

        mcp_server.AddTool("self.lamp.turn_off", "Turn off the lamp", PropertyList(), [this](const PropertyList& properties) -> ReturnValue {
            SetPower(false, true);
            return true;
        });
    }

    void OnPowerChanged(std::function<void(bool)> callback) {
        on_power_changed_ = std::move(callback);
    }

    void SetPower(bool on, bool notify = true) {
        if (gpio_num_ == GPIO_NUM_NC) {
            return;
        }
        power_ = on;
        gpio_set_level(gpio_num_, on ? 1 : 0);
        if (notify && on_power_changed_) {
            on_power_changed_(power_);
        }
    }

    bool IsPowerOn() const {
        return power_;
    }
};


#endif // __LAMP_CONTROLLER_H__
