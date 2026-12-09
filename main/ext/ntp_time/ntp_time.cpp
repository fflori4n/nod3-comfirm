#include "ntp_time.h"

esp_sntp_config_t Ntp_time::sntp_config = ESP_NETIF_SNTP_DEFAULT_CONFIG(sntp_primary_server_url);
time_t Ntp_time::rtc_current_time_unix{time(nullptr)};
time_t Ntp_time::esp_uptime{0};

Ntp_time::Ntp_time(void){

    time(&rtc_current_time_unix);
    setenv("TZ", time_zone_tz_code, 1);
    tzset();
}

// void Ntp_time::print_time(time_t& unix_time){

//     localtime_r(&unix_time, &tmCurrentTime);
//     strftime(strftimeBuffer, sizeof(strftimeBuffer), "%c", &tmCurrentTime);
//     ESP_LOGI("TIME_RTC", "Uptime: %lld, Unix: %lld, Local: %s",Ntp_time::esp_uptime, unix_time, strftimeBuffer);
//     return;
// }

void time_sync_notification_cb(struct timeval *tv)
{
    /* TODO: this is probably safe to do after an async callback, but depends on sdk, would be nice to check if reading RTC is threadsafe. */
    time_t new_rtc_update_time;
    esp_err_t rtc_valid = Ntp_time::get_system_time_unix(new_rtc_update_time);

    if(ESP_OK == rtc_valid)
    {
        Ntp_time::rtc_last_updated_at_unix = new_rtc_update_time;
        ESP_LOGI(Ntp_time::log_label_time, "EVENT: TIME SYNC: OK");
    }
    else
    {
        ESP_LOGW(Ntp_time::log_label_time, "EVENT: TIME SYNC: FAIL");
    }

    return;
}
/* NOTE: for some external source sync e.g. GNSS use:

    settimeofday(tv, NULL);
    ESP_LOGI(TAG, "Time is synchronized from custom code");
    sntp_set_sync_status(SNTP_SYNC_STATUS_COMPLETED);
    */

    /* EXAMPLE @: https://github.com/espressif/esp-idf/blob/v5.3.1/examples/protocols/sntp/main/sntp_example_main.c*/
// esp_err_t Ntp_time::sntp_init(const char* sntp_server_url, const uint32_t wait_sync, const uint32_t auto_sync_period = 0){
    
//     esp_err_t init_result{ESP_OK};
//     esp_sntp_config_t& sntp_config{Ntp_time::sntp_config};

//     /* TODO: do I need multiple sntp configs? probably not, so static is ok*/
//     sntp_config = ESP_NETIF_SNTP_DEFAULT_CONFIG_MULTIPLE(1, sntp_primary_server_url);
//     sntp_config.start = false;
//     sntp_config.server_from_dhcp = false;             // accept NTP offers from DHCP server, if any (need to enable *before* connecting)
//     sntp_config.renew_servers_after_new_IP = false;   // let esp-netif update configured SNTP server(s) after receiving DHCP lease
//     sntp_config.index_of_first_server = 1;           // updates from server num 1, leaving server 0 (from DHCP) intact
//     sntp_config.ip_event_to_renew = IP_EVENT_STA_GOT_IP;
//     sntp_config.sync_cb = time_sync_notification_cb; // only if we need the notification function

//     init_result = esp_netif_sntp_init(&(sntp_config));

//     sntp_set_sync_mode(SNTP_SYNC_MODE_SMOOTH); /* smooth only if max diff is less than 35mins. good for drift*/
//     sntp_set_sync_interval(sntp_sync_interval_ms);

//     if(true == Ntp_time::sntp_started){

//         if(wait_sync > 0){
//             ESP_LOGI("sntp", "Waiting for time sync...");
//             init_result = ESP_FAIL;
//             for(uint32_t time_sync_wait_timer = 0; time_sync_wait_timer < wait_sync; time_sync_wait_timer += 2000){
//                 if(ESP_ERR_TIMEOUT != esp_netif_sntp_sync_wait(2000 / portTICK_PERIOD_MS)){
//                     init_result = ESP_OK;
//                 }
//             }
//         }
//     }
   
//     return init_result;
// }

// inline void Ntp_time::start_sntp()
// {
//     if(false == Ntp_time::sntp_started)
//     {
//         ESP_LOGI("sntp", "Starting SNTP");
//         esp_err_t res = esp_netif_sntp_start();
//         if(ESP_OK == res)
//         {
//             Ntp_time::sntp_started = true;
//         }
//     }
// }

#define SNTP_PRIMARY_URL "pool.ntp.org"
constexpr uint32_t sntp_sync_period_ms{20 * 60 * 1000};

esp_err_t Ntp_time::sntp_request_sync(const uint16_t wait_sync = true, const time_t sync_timeout_ms = 10000, const bool block_sntp_after_synced = true)
{
    /* Check if internal RTC was sinced recently, if sync can be skipped entirely */
    /* Check if Wlan is connected */

    // if(false == wlan_iface.is_sta_connected())
    // {
    //     return ESP_ERR_INVALID_STATE;
    // }

    esp_err_t result{ESP_OK};
    esp_sntp_config_t& sntp_config{Ntp_time::sntp_config};

    sntp_config = ESP_NETIF_SNTP_DEFAULT_CONFIG(SNTP_PRIMARY_URL);

    sntp_config.start = false;
    sntp_config.server_from_dhcp = false;             // accept NTP offers from DHCP server, if any (need to enable *before* connecting)
    sntp_config.renew_servers_after_new_IP = false;   // let esp-netif update configured SNTP server(s) after receiving DHCP lease
    
    sntp_config.wait_for_sync = true;
    sntp_config.sync_cb = ((true == wait_sync) ? nullptr : time_sync_notification_cb); // only if we need the notification function

    sntp_set_sync_mode(SNTP_SYNC_MODE_SMOOTH); /* smooth only if max diff is less than 35mins. good for drift*/
    sntp_set_sync_interval(sntp_sync_period_ms);

    /* sntp service is started now, we will wait sync like this instead of using EVENT callbacks */
    /* NOTE: Sometimes sntp can crash ESP when initalized before wifi is initialized, so to make sure this is avoided, take this approach: */
    /* - Initalize sntp service ONLY when WLAN is already connected */
    /* - Optionally destroy after sync, and reinitialize the next time it is needed */
    /* so to keep it simple, exec will sync, then disable sntp service completely, and reenable it when needed, this also provides finer control when syncs happen */
    result = esp_netif_sntp_init(&sntp_config);

    if(result != ESP_OK)
    {
        ESP_LOGE("sntp", "abort. esp_netif_sntp_init failed: %s", esp_err_to_name(result));
        return ESP_ERR_INVALID_STATE;
    }

    result = esp_netif_sntp_start();
    if(ESP_OK != result)
    {
        ESP_LOGI("sntp", "failed to start sntp service %s", esp_err_to_name(result));
        return ESP_FAIL;
    }

    if(wait_sync == false)
    {
        ESP_LOGI("sntp", "sntp service running. watch for EVENT: TIME SYNC");
        return ESP_OK;
    }
    
    ESP_LOGE("sntp", "sntp service started. will wait for TIME_SYNC");
    for(uint16_t i = 0; i < (sync_timeout_ms/1000); i++)
    {
        // if(false == wlan_iface.is_sta_connected())
        // {
        //     result = ESP_ERR_INVALID_STATE;
        //     break;
        // }
        /* TODO: If wlan not connected, this is useless, so quit. */
        result = esp_netif_sntp_sync_wait(1000/portTICK_PERIOD_MS);
        if (ESP_OK == result) 
        {
            break;
        }
        // else if (result == ESP_ERR_NOT_FINISHED)
        // {
        //     /* Got new sync, but smooth transition is still happening, wait a little bit more */
        //     continue;
        // }
    }

    if(true == block_sntp_after_synced)
    {
        (void)esp_netif_sntp_deinit();
        ESP_LOGI("sntp", "service stopped.");
    }

    if(ESP_OK == result)
    {
        time_t new_rtc_update_time{};
        esp_err_t rtc_valid = Ntp_time::get_system_time_unix(new_rtc_update_time);

        if(ESP_OK == rtc_valid)
        {
            Ntp_time::rtc_last_updated_at_unix = new_rtc_update_time;
            /*ESP_LOGI(Ntp_time::log_label_time, "sntp: TIME SYNC: OK");*/
            char time_buffer[32]{};
            Ntp_time::get_system_time_cstr(time_buffer, "%Y-%m-%d %H:%M:%S");
            ESP_LOGI(Ntp_time::log_label_time, "sntp: TIME SYNC: OK,  time: %s", time_buffer);
            result = ESP_OK;
        }
        else
        {
            ESP_LOGW(Ntp_time::log_label_time, "sntp: TIME SYNC: TIME_FAIL");
            result = ESP_FAIL;
        }
    }
    else if(ESP_ERR_INVALID_STATE == result)
    {
        ESP_LOGW(Ntp_time::log_label_time, "sntp: TIME SYNC: WLAN DISCONNECT");
    }
    else
    {
        ESP_LOGW(Ntp_time::log_label_time, "sntp: TIME SYNC: TIMEOUT");
        result = ESP_ERR_TIMEOUT;
    }

    return result;
}



