#pragma once

#define NETWORK_MANAGER_TEST_STR "hello network manager 1.0"

#include <algorithm>
#include <mutex>
#include <cstring>
#include <atomic>

#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "lwip/err.h"
#include "lwip/sys.h"

#include <cstring>
#include <string>
#include <mutex>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

namespace NETWORK
{
    class Wlan{

        public:

            constexpr static char* network_tag{COLOR_BLUE "NETWORK" COLOR_WHITE};
            constexpr static char* net_scan_tag{COLOR_BLUE "NET_SCAN" COLOR_WHITE};
            constexpr static char* network_async_tag{COLOR_CYAN "NETWORK_ASINC" COLOR_WHITE};

            static inline std::mutex wlan_state_mutex{};
            static inline std::mutex wifi_driver_mutex{};
            static inline std::mutex wifi_driver_callback_mutex{};  /* Maybe it makes sense to use a separate mutex for callbacks because they are async compred to main task. */
            static inline std::mutex sniff_cb_mutex{};
            
            using mac_addr_t = std::array<uint8_t, 6>;
            static inline std::array<mac_addr_t, 100> known_mac_list{};

            enum class scan_state_t {
                IDLE,
                SCANNING,
                DONE
            };

            enum class wlan_state_t
            {

                NOT_INITIALIZED,
                INTERFACE_DOWN,
                STA_REQUEST_CONNECT,
                WAITING_EVENT_STA_CONNECT,
                WAITING_EVENT_STA_GOT_IP,
                STA_CONNECTED_RDY,
                STA_DISCONNECTED,
                STA_REQUEST_DISCONNECT,
                AP_STARTING,
                AP_ACTIVE_RDY,
                _UNDEFINED,
                ER_UNABLE_TO_LOCK,
                /* END */
                numof_wlan_states
            };

            enum class wlan_control_t
            {
                DISABLE,
                STA_ENABLE,
                AP_ENABLE,
                /* NOT CONNECTED SCANNING MODE? */
            };

            static inline std::atomic<scan_state_t> scan_state{scan_state_t::IDLE};
            inline static wlan_state_t wlan_state{Wlan::wlan_state_t::NOT_INITIALIZED};
            inline static wlan_state_t previous_wlan_state{wlan_state_t::INTERFACE_DOWN};
            std::atomic<wlan_control_t>wlan_control;
            inline static std::atomic<uint32_t>  switched_state_tm = 0;
            std::atomic<uint16_t> sta_stop_event;
            
            inline static wifi_config_t provisioning_ap_config = {
                    .ap = {
                        .ssid = "espC3_magpie",
                        .password = "123456789",
                        .ssid_len = strlen("espC3_magpie"),
                        .channel = 3,
                        .authmode = WIFI_AUTH_WPA2_PSK,
                        .max_connection = 10,
                        .pmf_cfg = {
                            .required = true,
                        },
                    },
                };
            
            static constexpr const wifi_scan_config_t ap_scan_config = { 
                .show_hidden = true, 
                .scan_type = WIFI_SCAN_TYPE_PASSIVE, 
                .scan_time = {.passive = 100}, 
                .home_chan_dwell_time = 250
            };

            constexpr static wifi_promiscuous_filter_t data_pkt_mask = {
                .filter_mask = WIFI_PROMIS_FILTER_MASK_DATA
            };

            inline static QueueHandle_t sniffd_pkt_queue{nullptr};
            inline static QueueHandle_t sniffd_ap_queue{nullptr};
            inline static QueueHandle_t sniffd_sta_queue{nullptr};

            std::tuple<esp_err_t, uint32_t> control_request(const wlan_control_t& new_wlan_command, bool wait_for_wlan_state = false, uint32_t timeout_ms = 0)
            {
                esp_err_t res = ESP_OK;
                wlan_state_t current_state = wlan_state_t::_UNDEFINED;
                wlan_state_t target_state = wlan_state_t::_UNDEFINED;

                if(current_state == wlan_state_t::ER_UNABLE_TO_LOCK){
                    res = ESP_FAIL;
                }

                uint32_t control_elapsed_time = esp_timer_get_sec();
                
                if(ESP_OK == res)
                {
                    wlan_control.store(new_wlan_command);

                    if(true == wait_for_wlan_state)
                    {
                        switch(new_wlan_command)
                        {
                            case wlan_control_t::DISABLE:
                            {
                                target_state = wlan_state_t::INTERFACE_DOWN;
                                break;
                            }
                            
                            case wlan_control_t::AP_ENABLE:
                            {
                                target_state = wlan_state_t::AP_ACTIVE_RDY;
                                break;
                            }

                            case wlan_control_t::STA_ENABLE:
                            {
                                target_state = wlan_state_t::STA_CONNECTED_RDY;
                                break;
                            }

                            default:
                            {
                                res = ESP_FAIL;
                                break;
                            }
                        }

                    }
                }

                if(ESP_OK == res)
                {
                    ESP_LOGI(NETWORK::Wlan::network_tag,"control_request: blocking thread while waiting wlan_state_t change: %s", Wlan::wlan_state_to_cstr(target_state));
                    /* Now wait for the state change to happen */
                    for(uint16_t i = 0; i < (timeout_ms/50); i++)
                    {
                        current_state = this->get_wlan_state();

                        if(current_state == target_state)
                        {
                            res = ESP_OK;
                            break;
                        }
                        else if(current_state >= wlan_state_t::ER_UNABLE_TO_LOCK){
                            res = ESP_FAIL;
                            break;
                        }
                        else if( i + 1 >= (timeout_ms/50))
                        {
                            res = ESP_ERR_TIMEOUT;
                        }

                        vTaskDelay(50/portTICK_PERIOD_MS);
                    }
                }

                control_elapsed_time = (esp_timer_get_sec() - control_elapsed_time);
                ESP_LOGI(NETWORK::Wlan::network_tag,"control_request: finished wait: %s, elapsed time: %ld", Wlan::wlan_state_to_cstr(target_state), control_elapsed_time);

                return {res, control_elapsed_time};
            }

            typedef struct
            {
                unsigned frame_ctrl : 16;
                unsigned duration_id : 16;
                uint8_t addr1[6]; /* receiver address */
                uint8_t addr2[6]; /* sender address */
                uint8_t addr3[6]; /* filtering address */
                unsigned sequence_ctrl : 16;
                uint8_t addr4[6]; /* optional */
            } wifi_ieee80211_mac_hdr_t;

            struct SniffedPacketInfo
            {
                wifi_ieee80211_mac_hdr_t hdr;
                int8_t rssi;
                uint8_t channel;
                uint16_t sig_len;
            };

            struct sniffed_device_t
            {
                char bssid[6] = {0xFF};
                bool assoc = false;
                signed rssi = -99;

                sniffed_device_t& operator=(const uint8_t* new_bssid)
                {
                    if (new_bssid != nullptr) {
                        memcpy(bssid, new_bssid, sizeof(bssid));
                    }

                    return *this;
                }
            };

            typedef struct
            {
                wifi_ieee80211_mac_hdr_t hdr;
                uint8_t payload[0]; /* network data ended with 4 bytes csum (CRC32) */
            } wifi_ieee80211_packet_t;

            typedef struct wlan_manager_stats_t{

                uint32_t connection_ok_sec;
                int rssi;
                uint16_t num_of_reconnect;


                uint8_t num_of_ap;
                uint8_t num_of_sta;
                uint8_t num_of_ap_current_channel;
                uint8_t num_of_sta_current_channel;
                uint8_t num_of_sta_connected_to_ap;
                uint8_t num_of_espressif_devices;

                float estimated_distance_from_ap;
                float connection_ok_hours;

                uint8_t channel;

            } wlan_manager_stats_t;

            static constexpr uint16_t wlan_scan_period_sec{60};
            static constexpr uint8_t numof_wlan_access_point_names{3};

            //static constexpr char* network_sensor_template = "\"w_rssi\":%.2f,\"w_dest\":%.2f,\"w_con_tm\":%.2f,\"w_recon\":%d,\"w_condev\":%d,\"w_alldev\":%d,\"w_chdev\":%d,\"w_apssid\":\"%s\"";
            //static constexpr time_t report_cycle_time_sec{2 * 60};
            //RTC_FAST_ATTR static inline time_t last_report_unix;

        public:
            char macAddressCStr[12+1]{};

            static wifi_init_config_t _wifiInitCfg;
            static wifi_config_t _wifiConfig;

            esp_netif_t* p_netif_sta    = nullptr;
            esp_netif_t* p_netif_ap     = nullptr;

        //    typedef struct wlan_access_point_id_t{

        //         const char* ssid;
        //         const char* passwd;
        //         uint64_t device_mac;
        //         uint8_t channel;
        //         int8_t low_rssi_tresh;
        //         uint8_t priority;
        //         uint8_t last_seen;

        //         float connect_score;

        //         void print(void){
        //             ESP_LOGI(log_label,"wlan_access_point_id_t:: %s, pass: %s, %12llx, CH%d, RSSI dropout: %d, prio: %d, last seen: %d", ssid, passwd, device_mac, channel, low_rssi_tresh, priority, last_seen);
        //         }
        //     }wlan_access_point_id_t;

            class Wlan_access_point{

                public:

                char ssid[32];
                char passwd[64];
                uint64_t device_mac;
                uint8_t channel;
                int8_t low_rssi_tresh;
                uint8_t priority;
                uint8_t last_seen;

                /*float connect_score;*/
                Wlan_access_point() = default;
                Wlan_access_point(char* ssid, char* passwd, const uint64_t device_mac, const uint8_t channel, const int8_t low_rssi, const uint8_t priority, uint8_t last_seen) : device_mac(device_mac),channel(channel),low_rssi_tresh(low_rssi),priority(priority),last_seen(last_seen)
                {
                    /* @TODO: some kind of warning when str truncated? */
                    strncpy(this->ssid, ssid, sizeof(this->ssid)/sizeof(char));
                    strncpy(this->passwd, passwd, sizeof(this->passwd)/sizeof(char));
                }

                Wlan_access_point(const Wlan_access_point& other){
                    this->device_mac = other.device_mac;
                    this->channel = other.channel;
                    this->low_rssi_tresh = other.low_rssi_tresh;
                    this->priority = other.priority;
                    this->last_seen = other.last_seen;

                    strncpy(this->ssid, other.ssid, sizeof(this->ssid)/sizeof(char));
                    strncpy(this->passwd, other.passwd, sizeof(this->passwd)/sizeof(char));
                }

                void print(void){
                    ESP_LOGI(log_label,"WLAN_AP: %s, pass: %s, %12llx, CH%d, RSSI dropout: %d, prio: %d, last seen: %d", ssid, passwd, device_mac, channel, low_rssi_tresh, priority, last_seen);
                }

                char* get_ssid() const { return const_cast<char*>(ssid); }
            };

            /* arraylist to hold APs that are preset for connection if present */
            static uint8_t associated_ap_index;
            

            //static constexpr uint8_t maximum_number_of_APs{20};
            //static constexpr uint8_t maimum_number_of_STAs{80};
            //static constexpr bool enable_switch_to_higher_prio{false}; /* this will allow the ESP to leave a good connection and switch AP if a higher prio AP is present, TODO: could be used for OTA update, with a predefined name or prio*/
            
            // static RTC_FAST_ATTR std::array<wlan_scan_devices_t, (maximum_number_of_APs + maimum_number_of_STAs)> wlan_device_list;
            static std::array<Wlan_access_point, numof_wlan_access_point_names>  access_point_list;
            //static uint64_t esp_my_mac;
            

            static RTC_FAST_ATTR wlan_manager_stats_t statistics;

            uint16_t scan_period_counter = 0;
            constexpr static char* log_label{"\x1b[34mNETWORK"};
            constexpr static char* log_label_scan{"\x1b[34mSCAN"};

           // static uint64_t macAddress;
            uint32_t wifi_connected_sec;
            uint32_t wifi_trying_to_connect;
            static bool wifi_ext_task_inhibit_flag;
            inline static char* ssid_name = "";

            //inline static uint16_t num_of_active_ap_scanned = maximum_number_of_APs;
            //inline RTC_FAST_ATTR static wifi_ap_record_t ap_info[maximum_number_of_APs];
            //inline RTC_FAST_ATTR static uint16_t ap_count = 0;
            


            
        public:

            static void network_event_handler(void *event_handler_arg, esp_event_base_t event_base, int32_t event_id,void *event_data);

            esp_err_t init(void);
            esp_err_t start_ap(void);

            static float estimate_ap_dist_from_rssi(int8_t rssi);

            static void wlan_promiscuous_handler(void *buff, wifi_promiscuous_pkt_type_t type);
            
            // esp_err_t get_service_data(char *text_buffer, int16_t text_buffer_size)
            // {

            //     esp_wifi_sta_get_rssi(&statistics.rssi);

            //     float ap_dist_estimated = estimate_ap_dist_from_rssi(statistics.rssi);
                
            //     int16_t res = snprintf(text_buffer, text_buffer_size, network_sensor_template,
            //                            (float)statistics.rssi,                                  /* w_rssi */
            //                            ap_dist_estimated,  
            //                            (float)(statistics.connection_ok_sec* 1.0/3600.0),     /* w_con_tm */
            //                            (int16_t)(statistics.num_of_reconnect),                                                                                                /* w_recon */
            //                            (int16_t)(statistics.num_of_sta_connected_to_ap),                                                            /* w_condev */
            //                            (int16_t)(statistics.num_of_ap + statistics.num_of_sta),                                                     /* w_alldev */
            //                            (int16_t)(statistics.num_of_ap_current_channel + statistics.num_of_sta_current_channel),                     /* w_chdev */
            //                            Wlan::access_point_list[Wlan::associated_ap_index].ssid
            //                            );
            //     if ((res < 0) || (res >= text_buffer_size))
            //     {
            //         return ESP_FAIL;
            //     }
            //     return ESP_OK;
            // }

            wlan_state_t get_wlan_state(void) {
                std::unique_lock<std::mutex> lock(wlan_state_mutex, std::try_to_lock);

                if (true == lock.owns_lock())
                {
                    return wlan_state;
                }
                else 
                {
                    return wlan_state_t::ER_UNABLE_TO_LOCK;
                }
            }

            wlan_state_t get_previous_state(void) {
                std::unique_lock<std::mutex> lock(wlan_state_mutex, std::try_to_lock);

                if (true == lock.owns_lock())
                {
                    return previous_wlan_state;
                }
                else 
                {
                    return wlan_state_t::ER_UNABLE_TO_LOCK;
                }
            }

            esp_err_t set_wlan_state(const wlan_state_t new_wlan_state){
                std::unique_lock<std::mutex>lock(wlan_state_mutex, std::try_to_lock);

                if(true == lock.owns_lock())
                {
                    if(wlan_state != new_wlan_state)
                    {
                        constexpr static char* state_change_log{COLOR_BLUE "wlan_state_t CHANGE:" COLOR_WHITE};

                        ESP_LOGI(NETWORK::Wlan::network_tag, "%s %s -> %s, elapsed %lld secs", state_change_log,  Wlan::wlan_state_to_cstr(wlan_state), Wlan::wlan_state_to_cstr(new_wlan_state), ((esp_timer_get_sec() + 1) - switched_state_tm));
                        previous_wlan_state = wlan_state;
                        wlan_state = new_wlan_state;
                        switched_state_tm = esp_timer_get_sec();
                    }
                }
                else
                {
                    return ESP_FAIL;
                }

                return ESP_OK;
            }

            static const char* wlan_state_to_cstr(wlan_state_t state)
            {
                switch (state) {
                    case wlan_state_t::NOT_INITIALIZED:               return "NOT_INITIALIZED";
                    case wlan_state_t::INTERFACE_DOWN:                return "INTERFACE_DOWN";
                    case wlan_state_t::STA_REQUEST_CONNECT:                   return "STA_CONNECT";
                    case wlan_state_t::WAITING_EVENT_STA_CONNECT:     return "WAITING_EVENT_STA_CONNECT";
                    case wlan_state_t::WAITING_EVENT_STA_GOT_IP:      return "WAITING_EVENT_STA_GOT_IP";
                    case wlan_state_t::STA_CONNECTED_RDY:             return "STA_CONNECTED_RDY";
                    case wlan_state_t::AP_ACTIVE_RDY:                 return "AP_ACTIVE_RDY";
                    case wlan_state_t::STA_DISCONNECTED:              return "STA_DISCONNECTED";
                    case wlan_state_t::STA_REQUEST_DISCONNECT:        return "STA_REQUEST_DISCONNECT";
                    case wlan_state_t::_UNDEFINED:            return "_UNDEFINED";
                    case wlan_state_t::ER_UNABLE_TO_LOCK:             return "ER_UNABLE_TO_LOCK";
                    default:                                          return "UNKNOWN";
                }
            }

            static const char* ip_event_to_string(ip_event_t event)
            {
                switch (event) {
                    case IP_EVENT_STA_GOT_IP:    return "STA_GOT_IP";
                    case IP_EVENT_STA_LOST_IP:   return "STA_LOST_IP";
                    case IP_EVENT_GOT_IP6:       return "GOT_IP6";
                    case IP_EVENT_ETH_GOT_IP:    return "ETH_GOT_IP";
                    case IP_EVENT_ETH_LOST_IP:   return "ETH_LOST_IP";
                    case IP_EVENT_PPP_GOT_IP:    return "PPP_GOT_IP";
                    case IP_EVENT_PPP_LOST_IP:   return "PPP_LOST_IP";
                    case IP_EVENT_TX_RX:         return "RX_TX";
                    default:                     return "UNDEFINED";
                }
            }

            static const char* wifi_event_to_string(wifi_event_t event)
            {
                switch (event) {
                    case WIFI_EVENT_WIFI_READY:             return "WIFI_READY";
                    case WIFI_EVENT_SCAN_DONE:              return "SCAN_FINISHED";
                    case WIFI_EVENT_STA_START:              return "STA_START";
                    case WIFI_EVENT_STA_STOP:               return "STA_STOP";
                    case WIFI_EVENT_STA_CONNECTED:          return "STA_CONNECTED";
                    case WIFI_EVENT_STA_DISCONNECTED:       return "\x1b[31mSTA_DISCONNECTED";
                    case WIFI_EVENT_STA_AUTHMODE_CHANGE:    return "STA_AUTHMODE_CHANGE";
                    case WIFI_EVENT_STA_WPS_ER_SUCCESS:     return "WPS_ER_SUCCESS";
                    case WIFI_EVENT_STA_WPS_ER_FAILED:      return "WPS_ER_FAILED";
                    case WIFI_EVENT_STA_WPS_ER_TIMEOUT:     return "WPS_ER_TIMEOUT";
                    case WIFI_EVENT_STA_WPS_ER_PIN:         return "WPS_ER_PIN";
                    case WIFI_EVENT_STA_WPS_ER_PBC_OVERLAP: return "WPS_ER_PBC_OVERLAP";
                    case WIFI_EVENT_AP_START:               return "AP_START";
                    case WIFI_EVENT_AP_STOP:                return "AP_STOP";
                    case WIFI_EVENT_AP_STACONNECTED:        return "AP_STADEV_CONNECT";
                    case WIFI_EVENT_AP_STADISCONNECTED:     return "AP_STADEV_DISCONNECT";
                    case WIFI_EVENT_AP_PROBEREQRECVED:      return "AP_PROBE_REQ";
                    case WIFI_EVENT_FTM_REPORT:             return "FTM_REPORT_RDY";
                    case WIFI_EVENT_STA_BSS_RSSI_LOW:       return "RSSI_LOW_ALERT";
                    case WIFI_EVENT_ACTION_TX_STATUS:       return "ACTION_TX_STATUS";
                    case WIFI_EVENT_ROC_DONE:               return "ROC_DONE";
                    case WIFI_EVENT_STA_BEACON_TIMEOUT:     return "\x1b[31mSTA_BEACON_TIMEOUT";
                    case WIFI_EVENT_CONNECTIONLESS_MODULE_WAKE_INTERVAL_START: return "CONNECTIONLESS_MODULE_WAKE_INTERVAL_START";
                    case WIFI_EVENT_AP_WPS_RG_SUCCESS:      return "AP_WPS_RG_SUCCESS";
                    case WIFI_EVENT_AP_WPS_RG_FAILED:       return "AP_WPS_RG_FAILED";
                    case WIFI_EVENT_AP_WPS_RG_TIMEOUT:      return "AP_WPS_RG_TIMEOUT";
                    case WIFI_EVENT_AP_WPS_RG_PIN:          return "AP_WPS_RG_PIN";
                    case WIFI_EVENT_AP_WPS_RG_PBC_OVERLAP:  return "AP_WPS_RG_PBC_OVERLAP";
                    case WIFI_EVENT_ITWT_SETUP:             return "ITWT_SETUP";
                    case WIFI_EVENT_ITWT_TEARDOWN:          return "ITWT_TEARDOWN";
                    case WIFI_EVENT_ITWT_PROBE:             return "ITWT_PROBE";
                    case WIFI_EVENT_ITWT_SUSPEND:           return "ITWT_SUSPEND";
                    case WIFI_EVENT_TWT_WAKEUP:             return "TWT_WAKEUP";
                    case WIFI_EVENT_BTWT_SETUP:             return "BTWT_SETUP";
                    case WIFI_EVENT_BTWT_TEARDOWN:          return "BTWT_TEARDOWN";
                    case WIFI_EVENT_NAN_STARTED:            return "NAN_STARTED";
                    case WIFI_EVENT_NAN_STOPPED:            return "NAN_STOPPED";
                    case WIFI_EVENT_NAN_SVC_MATCH:          return "NAN_SVC_MATCH";
                    case WIFI_EVENT_NAN_REPLIED:            return "NAN_REPLIED";
                    case WIFI_EVENT_NAN_RECEIVE:            return "NAN_RECEIVE";
                    case WIFI_EVENT_NDP_INDICATION:         return "NDP_INDICATION";
                    case WIFI_EVENT_NDP_CONFIRM:            return "NDP_CONFIRM";
                    case WIFI_EVENT_NDP_TERMINATED:         return "NDP_TERMINATED";
                    case WIFI_EVENT_HOME_CHANNEL_CHANGE:    return "HOME_CHANNEL_CHANGE";
                    case WIFI_EVENT_STA_NEIGHBOR_REP:       return "STA_NEIGHBOR_REP";
                    default:                                return "UNDEFINED";
                }
            }

            static const char* auth_mode_str(wifi_auth_mode_t authmode) {
                switch (authmode) {
                    case WIFI_AUTH_OPEN:            return "OPEN";
                    case WIFI_AUTH_WEP:             return "WEP";
                    case WIFI_AUTH_WPA_PSK:         return "WPA_PSK";
                    case WIFI_AUTH_WPA2_PSK:        return "WPA2_PSK";
                    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA_WPA2_PSK";
                    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2_ENTERPRISE";
                    case WIFI_AUTH_WPA3_PSK:        return "WPA3_PSK";
                    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2_WPA3_PSK";
                    default:                        return "UNKNOWN";
                }
            }

            const char * wifi_sniffer_packet_type2str(wifi_promiscuous_pkt_type_t type)
            {
                switch(type) {
                    case WIFI_PKT_MGMT: return "MGMT";
                    case WIFI_PKT_DATA: return "DATA";
                    default:  
                    case WIFI_PKT_MISC: return "MISC";
                }
            }

            inline bool is_sta_connected(void)
            {
                wlan_state_t current_state = get_wlan_state();

                /* TODO: add a way to set a bit of delay, for stable connection */
                if(wlan_state_t::STA_CONNECTED_RDY == current_state)
                {
                    return true;
                }

                return false;
            };

            // void print_scanned_aps() {

            //     memset(Wlan::ap_info, 0, sizeof(Wlan::ap_info));
            //     esp_err_t err = esp_wifi_scan_get_ap_records(&(Wlan::num_of_active_ap_scanned), Wlan::ap_info);
            //     if (err != ESP_OK) {
            //         ESP_LOGE(NETWORK::Wlan::network_tag, "Failed to get AP records: %s", esp_err_to_name(err));
            //         return;
            //     }

            //     ESP_LOGI(NETWORK::Wlan::network_tag, "Total APs found: %u", Wlan::num_of_active_ap_scanned);

            //     for (uint16_t i = 0; i < Wlan::num_of_active_ap_scanned; i++) {
            //         const wifi_ap_record_t &ap = Wlan::ap_info[i];

            //         ESP_LOGI(NETWORK::Wlan::network_tag, "[%02u] SSID: %-32s | RSSI: %4d | CH: %2u | Auth: %-15s | MAC: %02X:%02X:%02X:%02X:%02X:%02X",
            //                 i + 1,
            //                 reinterpret_cast<const char*>(ap.ssid),
            //                 ap.rssi,
            //                 ap.primary,
            //                 auth_mode_str(ap.authmode),
            //                 ap.bssid[0], ap.bssid[1], ap.bssid[2],
            //                 ap.bssid[3], ap.bssid[4], ap.bssid[5]);
            //     }
            // }

    //         wifi_ap_record_t ap_info;
        
    
    // // Ensure the station is connected before calling
    // esp_err_t err = esp_wifi_sta_get_ap_info(&ap_info);
    // if (err == ESP_OK) {
    //     ESP_LOGI(TAG, "Connected to AP SSID: %s", ap_info.ssid);
    //     ESP_LOGI(TAG, "AP MAC (BSSID): " MACSTR, MAC2STR(ap_info.bssid));

            static void sniffer_print_task() {
                SniffedPacketInfo pkt;

                while (true) {
                    if (xQueueReceive(sniffd_pkt_queue, &pkt, portMAX_DELAY) == pdTRUE) {
                        const auto &h = pkt.hdr;

                        ESP_LOGI(NETWORK::Wlan::network_tag,
                                "CH:%02u | RSSI:%4d | Len:%4u | FC:0x%04X | Dur:%5u | Seq:0x%04X | "
                                "Addr1:%02X:%02X:%02X:%02X:%02X:%02X | "
                                "Addr2:%02X:%02X:%02X:%02X:%02X:%02X | "
                                "Addr3:%02X:%02X:%02X:%02X:%02X:%02X",
                                pkt.channel,
                                pkt.rssi,
                                pkt.sig_len,
                                h.frame_ctrl,
                                h.duration_id,
                                h.sequence_ctrl,
                                h.addr1[0], h.addr1[1], h.addr1[2], h.addr1[3], h.addr1[4], h.addr1[5],
                                h.addr2[0], h.addr2[1], h.addr2[2], h.addr2[3], h.addr2[4], h.addr2[5],
                                h.addr3[0], h.addr3[1], h.addr3[2], h.addr3[3], h.addr3[4], h.addr3[5]);
                    }
                }

                // sniffd_sta_queue
            }

            void process_sniff_devices()
            {
                Wlan::sniffed_device_t device;
                printf("AP devices:");
                while (xQueueReceive(Wlan::sniffd_ap_queue, &device, 0) == pdTRUE)
                {
                    printf("Got device: %02X:%02X:%02X:%02X:%02X:%02X | %s\n",
                        (uint8_t)device.bssid[0],
                        (uint8_t)device.bssid[1],
                        (uint8_t)device.bssid[2],
                        (uint8_t)device.bssid[3],
                        (uint8_t)device.bssid[4],
                        (uint8_t)device.bssid[5],
                        (device.assoc ? "LOC" : "x"));
                }
                printf("STA devices:");
                while (xQueueReceive(Wlan::sniffd_sta_queue, &device, 0) == pdTRUE)
                {
                    printf("Got device: %02X:%02X:%02X:%02X:%02X:%02X | %s\n",
                        (uint8_t)device.bssid[0],
                        (uint8_t)device.bssid[1],
                        (uint8_t)device.bssid[2],
                        (uint8_t)device.bssid[3],
                        (uint8_t)device.bssid[4],
                        (uint8_t)device.bssid[5],
                        (device.assoc ? "LOC" : "x"));
                }
            }
    };
}


