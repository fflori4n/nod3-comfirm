#ifndef SLEEP_MAN_H
#define SLEEP_MAN_H

#include <cstdint>
#include <esp_err.h>
#include <esp_sleep.h>

RTC_FAST_ATTR time_t nv_mcu_sleep_sec;
RTC_FAST_ATTR time_t nv_mcu_awake_sec;
RTC_FAST_ATTR time_t nv_last_deep_sleep_entered_exited_at_unix;

class Sleep_manager{

    private:

        uint64_t scheduled_time_until_wake_ms;
    public:
    

    private:

    // esp_err_t enable_hardware_power_save(){

    //     rtc_gpio_isolate(GPIO_NUM_12);
    //     return ESP_OK;
    // };

    public:

    Sleep_manager(){};

    // TODO: esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL)

    esp_err_t schedule_rtc_wakeup(const time_t& time_until_wake_ms){
        scheduled_time_until_wake_ms = time_until_wake_ms;
        return esp_sleep_enable_timer_wakeup(time_until_wake_ms * 1000);
    }

   inline esp_err_t execute_wake_stub(){

        time_t mcu_time_now_unix;
        esp_err_t res = Ntp_time::get_system_time_unix(mcu_time_now_unix);

        if(ESP_OK == res)
        {
            if(0 != nv_last_deep_sleep_entered_exited_at_unix){
                ESP_LOGW(nightman_tag, "woke up after: %lld seconds of deep sleep, setting current time as wake time", (mcu_time_now_unix - nv_last_deep_sleep_entered_exited_at_unix));
            
                nv_mcu_sleep_sec += (mcu_time_now_unix - nv_last_deep_sleep_entered_exited_at_unix);
                nv_last_deep_sleep_entered_exited_at_unix = mcu_time_now_unix;

            }
            else{

                ESP_LOGW(nightman_tag, "woke up after: [unknown] seconds of deep sleep, setting current time as wake time");
                nv_last_deep_sleep_entered_exited_at_unix = mcu_time_now_unix;

                return ESP_FAIL;
            }
        }
        else
        {
            //ESP_LOGW("NIGHTMAN", "woke up after [unknown] seconds of deep sleep");
            nv_last_deep_sleep_entered_exited_at_unix = 0;

            return ESP_FAIL;
        }

        return ESP_OK;
    }

    /* NOTE: https://stackoverflow.com/questions/76823215/deep-sleep-with-ext0-or-ext1-on-esp32-c3-mini-1 */
    /* a very clear answer from hcheung related to ESP C3 gpio wake sources, EXT0 and EXT1 are not available on C3 only S3.*/
    // esp_err_t enable_gpio_wakeup(void){

    //     gpio_wakeup_enable();
    //     esp_sleep_enable_gpio_wakeup();

    //     return ESP_OK;
    // }

    void update_awake_time(){


        time_t systime_unix;
        esp_err_t systime_validity = Ntp_time::get_system_time_unix(systime_unix);

        if(0 != nv_last_deep_sleep_entered_exited_at_unix){
            ESP_LOGW(nightman_tag, "MCU was awake for: %lld seconds. Uptime logged.", (systime_unix - nv_last_deep_sleep_entered_exited_at_unix));
            nv_mcu_awake_sec = (esp_timer_get_time()/1000000);/*mcu_time_now_unix - nv_last_deep_sleep_entered_exited_at_unix;*/
        }
        else if(ESP_OK == systime_validity){
            /* when there was no valid NTP time at last wake stup (after reset or poweron), deep sleep exited was set as 0. Now check if we have valid NTP time, and set last deep sleep exited retroactively */
            nv_last_deep_sleep_entered_exited_at_unix = (systime_unix - (esp_timer_get_time()/1000000));
        }
    }

    void enter_deep_sleep(void) { 

        /* Disconnect wifi AND wait for it to disconnect.*/
        wlan_interface.control_request(NETWORK::Wlan::wlan_control_t::DISABLE, true, 20000);
        
        /* TODO: check wakeup sources are enabled correctly*/
        /* TODO: check that sleep is scheduled for longer time than minimum */

        time_t systime_unix;
        esp_err_t systime_validity = Ntp_time::get_system_time_unix(systime_unix);

        ESP_LOGI(nightman_tag, "**** **** **** **** **** **** **** ****");
        ESP_LOGI(nightman_tag, "PREPARING FOR DEEP SLEEP:");

        if(scheduled_time_until_wake_ms != 0){
            ESP_LOGI(nightman_tag, "\tTIMER WAKE: [ enabled ] : timer is preloded to trigger after: %lldms", scheduled_time_until_wake_ms);
        }
        else{
             ESP_LOGI(nightman_tag, "\tTIMER WAKE: [ disabled ]");
        }

        //esp_sleep_enable_uart_wakeup(/*UART_NUM_0*/ 0u);
        //esp_deep_sleep_enable_gpio_wakeup(GPIO_NUM_20, ESP_GPIO_WAKEUP_GPIO_HIGH);

        if (ESP_OK == systime_validity)
        {
            nv_last_deep_sleep_entered_exited_at_unix = systime_unix; 
        }
        else
        {
            ESP_LOGW(nightman_tag, "could't get valid time before deep sleep start!");
            nv_last_deep_sleep_entered_exited_at_unix = 0;
        }
        nv_mcu_awake_sec += esp_timer_get_sec();

        ESP_LOGI(nightman_tag, "MCU was awake for: [RTC: %lld, ESP_timer: %lld] seconds, now setting unix deep sleep started at to current time.", (systime_unix - nv_last_deep_sleep_entered_exited_at_unix), (time_t)esp_timer_get_sec());
        ESP_LOGI(nightman_tag, "Device will reconnect on next wake...");
        ESP_LOGI(nightman_tag, "%s**** ESP IS ENTERING DEEP SLEEP NOW ****", COLOR_YELLOW);

        return esp_deep_sleep_start(); 
    }

};

#endif /* SLEEP_MAN_H */