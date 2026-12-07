#include "network_manager.h"
#include "network_credentials.h"

class ADC_continous;    /* forward declared because need to pause ADC when wifi is sta_begin ing*/
/* static member init */
NETWORK::Wlan wlan_interface;

namespace NETWORK
{
    Wlan::wlan_manager_stats_t Wlan::statistics;
    /*std::array<Wlan::wlan_scan_devices_t, (Wlan::maximum_number_of_APs + Wlan::maimum_number_of_STAs) > Wlan::wlan_device_list;*/
    
    bool Wlan::wifi_ext_task_inhibit_flag = true;
    uint8_t Wlan::associated_ap_index = 1;

    std::array<Wlan::Wlan_access_point, NETWORK::Wlan::numof_wlan_access_point_names>  Wlan::access_point_list = get_wlan_credentials();

    wifi_init_config_t Wlan::_wifiInitCfg = WIFI_INIT_CONFIG_DEFAULT();
    wifi_config_t Wlan::_wifiConfig{};

/* FROM: https://github.com/espressif/esp-idf/blob/master/examples/wifi/getting_started/station/main/station_example_main.c */
/* FROM: https://www.youtube.cnumof_wlan_access_point_namesom/watch?v=3dM6LiAriEg */ 
esp_err_t Wlan::init(void){

    esp_err_t retStatus = ESP_OK;

    if( wlan_state_t::NOT_INITIALIZED == wlan_state){

        /* NOTE: Dont forget to first do: esp_netif_init() and esp_event_loop_create_default() they are moved to main::init */

        std::unique_lock<std::mutex> wlan_iface_guard(wifi_driver_mutex, std::try_to_lock);
        retStatus = (true == wlan_iface_guard.owns_lock()) ? ESP_OK : ESP_FAIL;

        if (ESP_OK == retStatus)
        {
            /* register wifi event handler functions - these will create CBs for stepping through state machine */
            /* TODO: this has a mistake, if first returns ESP_ER, second ESP_OK exec will still continue. fix at some point...*/
            retStatus = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &network_event_handler, nullptr, nullptr);
            retStatus = esp_event_handler_instance_register(IP_EVENT,   ESP_EVENT_ANY_ID, &network_event_handler, nullptr, nullptr);
        }

        if((ESP_OK == retStatus) && (nullptr == p_netif_sta))
        {
            p_netif_sta = esp_netif_create_default_wifi_sta();
            retStatus = (nullptr == p_netif_sta) ? (ESP_FAIL) : (ESP_OK);
        }

        if(ESP_OK == retStatus)
        {
            retStatus = esp_wifi_init(&_wifiInitCfg);
        }
        
        if(ESP_OK == retStatus)
        {
            /* set WIFI power saving mode - more saving slower response */
            retStatus = esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
        }

        if(ESP_OK == retStatus)
        {
            const char* sta_ssid = Wlan::access_point_list[associated_ap_index].ssid;
            const char* sta_passwd = Wlan::access_point_list[associated_ap_index].passwd;

            // if(Nvs_Manager::config_in_use == user_cfg_basic.rdy_for_update)
            // {
            //     sta_ssid = user_cfg_basic.ssid;
            //     sta_passwd = user_cfg_basic.passwd;
            // }

            /* check if ssid or pass will be truncated, generate a warning, but continue */
            if(strlen(sta_ssid) >= 32u){ ESP_LOGW(log_label, "SSID too long, will be trancated to buffer size!"); }
            if(strlen(sta_passwd) >= 64u){ ESP_LOGW(log_label, "pass too long, will be trancated to buffer size!"); }

            snprintf(reinterpret_cast<char*>(_wifiConfig.sta.ssid), sizeof(_wifiConfig.sta.ssid),"%s", sta_ssid);
            snprintf(reinterpret_cast<char*>(_wifiConfig.sta.password), sizeof(_wifiConfig.sta.password),"%s", sta_passwd);
            ESP_LOGW(NETWORK::Wlan::log_label, "Reading creds from NVS: %s, STA will try to connect to %s : %s",((Nvs_Manager::config_in_use == user_cfg_basic.rdy_for_update) ? "OK" : "FAIL"), sta_ssid, sta_passwd);
        
            _wifiConfig.sta.scan_method = WIFI_FAST_SCAN;
            _wifiConfig.sta.bssid_set = false;
            _wifiConfig.sta.channel = Wlan::access_point_list[associated_ap_index].channel;
            _wifiConfig.sta.listen_interval = 20;
            _wifiConfig.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
            _wifiConfig.sta.threshold.rssi = -75;
            _wifiConfig.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
            _wifiConfig.sta.pmf_cfg.capable = true;
            _wifiConfig.sta.pmf_cfg.required = false;
            _wifiConfig.sta.failure_retry_cnt = 1;
        }

        if(ESP_OK == retStatus)
        {
            esp_wifi_set_config(WIFI_IF_STA, &_wifiConfig);
        }
    }
    return retStatus;
}

esp_err_t Wlan::start_ap(void){
    
    esp_err_t res = ESP_OK;
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    esp_netif_create_default_wifi_ap();

    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    res = esp_event_handler_instance_register(WIFI_EVENT,ESP_EVENT_ANY_ID,&network_event_handler,nullptr,nullptr);

    Wlan_access_point espap_provisioning_wlan = get_esp_ap_provisioning_credentials();

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = "espC3_magpie",
            .password = "123456789",
            .ssid_len = strlen("espC3_magpie"),
            .channel = 6,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .max_connection = 10,
            .pmf_cfg = {
                .required = true,
            },
        },
    };

    /* but actually change the AP credentials to the ones in network_credentials.h */
    snprintf((char*)wifi_config.ap.ssid, sizeof(wifi_config.ap.ssid), "%s", espap_provisioning_wlan.ssid);
    snprintf((char*)wifi_config.ap.password, sizeof(wifi_config.ap.password), "%s", espap_provisioning_wlan.passwd);
    wifi_config.ap.ssid_len = strlen((char*)wifi_config.ap.ssid);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    esp_netif_ip_info_t ip_info;
    esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");

    // esp_netif_ip_info_t ip;
    // IP4_ADDR(&ip.ip, 192,168,1,1);
    // IP4_ADDR(&ip.gw, 192,168,1,1);
    // IP4_ADDR(&ip.netmask, 255,255,255,0);

    // esp_netif_dhcps_stop(ap_netif);
    // esp_netif_set_ip_info(ap_netif, &ip);
    // esp_netif_dhcps_start(ap_netif);

    if (ap_netif &&
        esp_netif_get_ip_info(ap_netif, &ip_info) == ESP_OK)
    {
        ESP_LOGI("wifi_AP","AP IP: " IPSTR, IP2STR(&ip_info.ip));
    }

    wlan_state = wlan_state_t::AP_ACTIVE_RDY;

    ESP_LOGI("wifi_AP", "wifi_init_softap finished. SSID:%s password:%s channel:%d", wifi_config.ap.ssid, wifi_config.ap.password, wifi_config.ap.channel);

    return res;
}

void Wlan::network_event_handler(void *event_handler_arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    constexpr uint16_t lock_attempt_timeout_ms{100};
    constexpr uint16_t islocked_poll_ms{1};

    /* no multiple events at the same time.*/
    /* NOTE: wlan_state is protected by this different mutex, so also need this.*/

    std::unique_lock<std::mutex> wlan_event_callback_lock(wifi_driver_callback_mutex,std::defer_lock);

    for(uint16_t i = 0; !wlan_event_callback_lock.try_lock() && i < (lock_attempt_timeout_ms / islocked_poll_ms); ++i)
    {
        vTaskDelay(pdMS_TO_TICKS(islocked_poll_ms));
    }

    if (wlan_event_callback_lock.owns_lock()){

            if (IP_EVENT == event_base)
            {
                const ip_event_t event_type{static_cast<ip_event_t>(event_id)};

                switch (event_type)
                {
                case IP_EVENT_STA_GOT_IP:
                {
                    wlan_interface.set_wlan_state(wlan_state_t::STA_CONNECTED_RDY);
                    Ntp_time::start_sntp(); /* TODO: is this really the best place to put this??*/
                    break;
                }

                case IP_EVENT_STA_LOST_IP:
                {
                    wlan_interface.set_wlan_state(wlan_state_t::WAITING_EVENT_STA_GOT_IP);
                    break;
                }

                default:
                    /* do nothing */
                    break;
                }
            }
            else if (WIFI_EVENT == event_base)
            {
                const wifi_event_t event_type{static_cast<wifi_event_t>(event_id)};

                switch (event_type)
                {
                case WIFI_EVENT_STA_START:
                {
                    wlan_interface.set_wlan_state(wlan_state_t::WAITING_EVENT_STA_CONNECT);
                    break;
                }

                case WIFI_EVENT_STA_STOP:
                {
                    /* Very much overkill, but trying to use the proper way, also this will exit after a single try whatever happens */
                    // uint16_t sta_stop_events = wlan_interface.sta_stop_event.load(std::memory_order_relaxed);

                    // if(sta_stop_events <= 0xFFFE){
                    //     wlan_interface.sta_stop_event.compare_exchange_weak(sta_stop_events, (sta_stop_events + 1), std::memory_order_acq_rel, std::memory_order_relaxed);
                    // }
                    wlan_interface.sta_stop_event++;
                    break;
                }

                case WIFI_EVENT_STA_CONNECTED:
                {
                    wlan_interface.set_wlan_state(wlan_state_t::WAITING_EVENT_STA_GOT_IP);
                    Wlan::statistics.num_of_reconnect++;
                    break;
                }

                case WIFI_EVENT_STA_BEACON_TIMEOUT:
                case WIFI_EVENT_STA_DISCONNECTED:
                {
                    wlan_interface.set_wlan_state(wlan_state_t::STA_DISCONNECTED);
                    wlan_interface.statistics.connection_ok_sec = 0;
                    break;
                }

                case WIFI_EVENT_AP_STACONNECTED:
                {
                    wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*) event_data;
                    ESP_LOGI(NETWORK::Wlan::network_async_tag, "station "MACSTR" join, AID=%d", MAC2STR(event->mac), event->aid);
                    break;
                }

                case WIFI_EVENT_AP_STADISCONNECTED:
                {
                    wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*) event_data;
                    ESP_LOGI(NETWORK::Wlan::network_async_tag, "station "MACSTR" leave, AID=%d, reason=%d", MAC2STR(event->mac), event->aid, event->reason);
                    break;
                }

                case WIFI_EVENT_SCAN_DONE:
                {
                    Wlan::scan_state.store(Wlan::scan_state_t::DONE);
                }

                default:
                    /* do nothing */
                    break;
                }
            }

        /* Print events to dbg terminal - this will take longer but does not need lock so will not block */
        auto debug_print_event = [](esp_event_base_t event_base, int32_t event_id, void *event_data){

            if (event_base == IP_EVENT)
            {
                ESP_LOGI(NETWORK::Wlan::network_async_tag, "IP_EVENT::%s", ip_event_to_string(static_cast<ip_event_t>(event_id)));
            }
            else if (event_base == WIFI_EVENT)
            {
                // Wi-Fi event handling
                ESP_LOGI(NETWORK::Wlan::network_async_tag, "WIFI_EVENT::%s", wifi_event_to_string(static_cast<wifi_event_t>(event_id)));
                            /* on disconnect event:*/
                if(static_cast<wifi_event_t>(event_id) == WIFI_EVENT_STA_DISCONNECTED){
                    wifi_event_sta_disconnected_t* disconnect_event_data = static_cast<wifi_event_sta_disconnected_t*>(event_data);
                    ESP_LOGI(NETWORK::Wlan::network_async_tag, "EVENT_DATA::%d, %d", disconnect_event_data->rssi, disconnect_event_data->reason);
                }
            }
            else
            {
                ESP_LOGW(NETWORK::Wlan::network_async_tag, "unexpected event type: %s", event_base);
            }

        };

        debug_print_event(event_base, event_id, event_data);
    }
    else
    {
        ESP_LOGW(NETWORK::Wlan::network_async_tag, "wlan event dropped. handler busy based on mutex");
        return;
    }
}

float Wlan::estimate_ap_dist_from_rssi(int8_t rssi){

    constexpr float ap_txpwr_at1m{-35.0};   /* measured tx power in dBm at 1 meter (just guessing not measured cause lazy) */
    constexpr float path_loss_factor{3.0};

    if((rssi > -99) && (rssi <= 0)){
        return pow(10, (ap_txpwr_at1m - rssi) / (10.0 * path_loss_factor));
    }
    return -1.0;
}

void Wlan::wlan_promiscuous_handler(void *buff, wifi_promiscuous_pkt_type_t type)
{
    if (type != WIFI_PKT_DATA || buff == nullptr || sniffd_pkt_queue == nullptr)
    {
        return;
    }

    const auto *ppkt = static_cast<const wifi_promiscuous_pkt_t *>(buff);
    
    // Guard against malformed/truncated frames shorter than the 24-byte MAC header
    if (ppkt->rx_ctrl.sig_len < sizeof(wifi_ieee80211_mac_hdr_t)) {
        return;
    }

    /* Seems legit, expect longer processing, better lock it. */
    std::unique_lock<std::mutex> sniff_guard(Wlan::sniff_cb_mutex,std::try_to_lock);

    if(false == sniff_guard.owns_lock())
    {
        return;
    }

    const auto *hdr = reinterpret_cast<const wifi_ieee80211_mac_hdr_t *>(ppkt->payload);

    /* Check if one either source or dest address is from our AP */
    char this_ap_mac[6] = { 0x20,0xE1,0x5D,0xBC,0x9A,0x80 };
    char invalid_mac[6] = { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF };    /* TODO: there is probably an easier way, invert and compare to 0?? */
    
    SniffedPacketInfo info;
    std::memcpy(&info.hdr, hdr, sizeof(wifi_ieee80211_mac_hdr_t));
    info.rssi =     ppkt->rx_ctrl.rssi;
    info.channel =  ppkt->rx_ctrl.channel;
    info.sig_len =  ppkt->rx_ctrl.sig_len;

    xQueueSend(sniffd_pkt_queue, &info, 0);

    uint8_t to_from_ds = (hdr->frame_ctrl >> 8) & 0x03;

    Wlan::sniffed_device_t sniff_ap_dev;
    Wlan::sniffed_device_t sniff_sta_dev;

    if(0b01 == to_from_ds)
    {
        /* ADDR1 = AP, ADDR2 = STA */
        sniff_ap_dev =  hdr->addr1;
        sniff_sta_dev = hdr->addr2;
    }
    else if(0b10 == to_from_ds)
    {
        /* ADDR1 = STA, ADDR2 = AP */
        sniff_ap_dev =  hdr->addr2;
        sniff_sta_dev = hdr->addr1;
    }
    else
    {
       return;
    }

    /* The AP we are connected to shows up in header, so mark both as associated with current AP (NOTE: also counts this ESP device) */
    if((0 == memcmp(sniff_ap_dev.bssid, this_ap_mac, 6))){
        sniff_ap_dev.assoc = true;
        sniff_sta_dev.assoc = true;
    }

    if(0 != memcmp(sniff_sta_dev.bssid, invalid_mac, 6))
    {
        xQueueSend(Wlan::sniffd_sta_queue, &sniff_sta_dev, 0);
    }

    if(0 != memcmp(sniff_ap_dev.bssid, invalid_mac, 6))
    {
        xQueueSend(Wlan::sniffd_ap_queue, &sniff_ap_dev, 0);
    }
}

void task_wlan_manager(void *parameters){

        // some problems: https://github.com/espressif/arduino-esp32/issues/6430

        constexpr uint16_t WIFI_CONNECTION_CHECK_DELAY_SEC{5};
        constexpr uint16_t WIFI_CONNECTION_ATTEMPT_TIMEOUT_SEC{20};
        constexpr uint16_t WIFI_PAUSE_BEFORE_RECONNECT_ATTEMPT_SEC{20};

        ESP_LOGI(NETWORK::Wlan::network_tag, "WIFI TASK STARTED");

//#define NETWORK_SCAN_EN
#ifdef NETWORK_SCAN_EN
        Wlan::sniffd_pkt_queue =    xQueueCreate(32, sizeof(Wlan::SniffedPacketInfo));
        Wlan::sniffd_ap_queue =     xQueueCreate(50, sizeof(Wlan::sniffed_device_t));
        Wlan::sniffd_sta_queue =    xQueueCreate(100, sizeof(Wlan::sniffed_device_t));
#endif

        for(;;)
        {
            auto wlan_iface_status = wlan_interface.get_wlan_state();
            auto wlan_control_command = wlan_interface.wlan_control.load();

            /*ESP_LOGI(NETWORK::Wlan::network_tag, "Wlan state machine %s", Wlan::wlan_state_to_cstr(wlan_iface_status));*/
            if(Wlan::wlan_state_t::ER_UNABLE_TO_LOCK == wlan_iface_status){
                continue;
            }

            switch(wlan_iface_status)
            {
                case Wlan::wlan_state_t::NOT_INITIALIZED:
                {
                    esp_err_t res = wlan_interface.init();
                    if(ESP_OK == res)
                    {
                        ESP_LOGI(NETWORK::Wlan::network_tag, "WLAN interface initialized.");
                    }
                    wlan_interface.set_wlan_state(Wlan::wlan_state_t::INTERFACE_DOWN);

                    break;
                }

                case Wlan::wlan_state_t::INTERFACE_DOWN:
                {
                    auto set_wlam_mode_to_null = []() -> esp_err_t
                    {
                        std::unique_lock<std::mutex> wlan_iface_guard(Wlan::wifi_driver_mutex, std::try_to_lock);
                        if (false == wlan_iface_guard.owns_lock())
                        {
                            return ESP_FAIL;
                        }

                        wifi_mode_t mode = WIFI_MODE_NULL;
                        esp_err_t er = esp_wifi_get_mode(&mode);

                        if((ESP_OK == er) && (mode != WIFI_MODE_NULL))
                        {
                            er = esp_wifi_set_mode(WIFI_MODE_NULL);
                        }

                        /* esp_wifi_deinit(); */
                        /* esp_wifi_clear_default_wifi_driver_and_handlers(p_netif); */
                        /* esp_netif_destroy(p_netif); */

                        return er;
                    };

                    if((Nvs_Manager::config_in_use != user_cfg_basic.rdy_for_update) || (Wlan::wlan_control_t::AP_ENABLE == wlan_control_command)){
                        wlan_interface.start_ap();
                        user_cfg_http_server = start_webserver();
                    }
                    else if((Wlan::wlan_control_t::STA_ENABLE == wlan_control_command))
                    {
                        wlan_interface.set_wlan_state(Wlan::wlan_state_t::STA_REQUEST_CONNECT);
                    }
                    else
                    {
                        /* NOTE: Regarding DEEP SLEEP: apperantly the recommended way in ESP_IDF is to not deinitalize mem, and not unregister event handlers before sleep. esp_wifi_stop is enough. */
                        /* Wlan::wlan_control_t::DISABLE is a safe place to activate sleep modes. */
                        /*(void)set_wlam_mode_to_null();*/
                    }

                    break;
                }

                case Wlan::wlan_state_t::STA_REQUEST_CONNECT:
                {
                    auto request_wlan_connect = []() -> esp_err_t {
                        std::unique_lock<std::mutex> wlan_iface_guard(Wlan::wifi_driver_mutex, std::try_to_lock);
                        if (false == wlan_iface_guard.owns_lock())
                        {
                            return ESP_FAIL;
                        }

                        wifi_mode_t mode = WIFI_MODE_NULL;
                        esp_err_t er = esp_wifi_get_mode(&mode);

                        if((ESP_OK == er) && (mode != WIFI_MODE_STA))
                        {
                            /*esp_wifi_stop();*/
                            esp_wifi_set_mode(WIFI_MODE_STA);
                        }
                        esp_wifi_start();
                        esp_wifi_set_max_tx_power(8.5 * 4);
                        esp_wifi_connect();
                        
                        return ESP_OK;
                    };

                    request_wlan_connect();
                    wlan_interface.set_wlan_state(Wlan::wlan_state_t::WAITING_EVENT_STA_CONNECT);
                    wlan_interface.wifi_trying_to_connect = 0;
                    break;
                }

                case Wlan::wlan_state_t::WAITING_EVENT_STA_CONNECT:
                {
                    /* NOTE: Waiting for WIFI_EVENT_STA_CONNECTED which will switch state to WAITING_EVENT_STA_GOT_IP */

                    uint32_t seconds_now = esp_timer_get_sec();
                    if(( seconds_now - Wlan::switched_state_tm) <= 20)
                    {
                        wlan_interface.wifi_trying_to_connect = (seconds_now - Wlan::switched_state_tm);
                    }
                    else
                    {
                        ESP_LOGW(NETWORK::Wlan::network_tag, "was not able to get EVENT_STA_CONNECT after %ld sec, STA will retry connecting after a brief cooldown", wlan_interface.wifi_trying_to_connect);
                        wlan_interface.set_wlan_state(Wlan::wlan_state_t::STA_REQUEST_DISCONNECT);
                    }

                    break;
                }

                case Wlan::wlan_state_t::WAITING_EVENT_STA_GOT_IP:
                {
                    /* NOTE: Waiting for IP_EVENT_STA_GOT_IP Event which will switch state to STA_CONNECTION_ESTABLISHED */

                    uint32_t seconds_now = esp_timer_get_sec();
                    if(( seconds_now - Wlan::switched_state_tm) >= 30)
                    {
                        ESP_LOGW(NETWORK::Wlan::network_tag, "was not able to get EVENT_STA_GOT_IP after %ld sec, STA will retry connecting after a brief cooldown", (seconds_now - Wlan::switched_state_tm));
                        wlan_interface.set_wlan_state(Wlan::wlan_state_t::STA_REQUEST_DISCONNECT);  /* NOTE: not really well tested this one... */
                    }
                    break;
                }

                case Wlan::wlan_state_t::STA_CONNECTED_RDY:
                {
                    wlan_interface.statistics.connection_ok_sec += WIFI_CONNECTION_CHECK_DELAY_SEC;
                    wlan_interface.wifi_trying_to_connect = 0;

                    if(Wlan::wlan_control_t::STA_ENABLE != wlan_control_command)
                    {
                        wlan_interface.set_wlan_state(Wlan::wlan_state_t::STA_REQUEST_DISCONNECT);
                    }

                    break;
                }

                case Wlan::wlan_state_t::STA_DISCONNECTED:
                {
                    uint32_t seconds_now = esp_timer_get_sec();
                    if(Wlan::wlan_control_t::STA_ENABLE != wlan_control_command)
                    {
                        wlan_interface.set_wlan_state(Wlan::wlan_state_t::STA_REQUEST_DISCONNECT);
                    }

                    if(( seconds_now - Wlan::switched_state_tm) >= 30)
                    {
                        wlan_interface.set_wlan_state(Wlan::wlan_state_t::STA_REQUEST_DISCONNECT);
                    }

                    break;
                }

                /* TODO: think about if wlan should be completely deinitialized before going to sleep? probably not, disconnect is enough */
                case Wlan::wlan_state_t::STA_REQUEST_DISCONNECT:
                {
                    wlan_interface.statistics.connection_ok_sec = 0;
                    wlan_interface.wifi_trying_to_connect = 0;

                    auto disconnect_stop_sta = []() -> esp_err_t {

                        constexpr uint16_t sta_stop_poll_cycle_ms{10};
                        constexpr uint16_t sta_stop_event_timeout_ms{3000/sta_stop_poll_cycle_ms};

                        std::unique_lock<std::mutex> wlan_iface_guard(Wlan::wifi_driver_mutex, std::try_to_lock);
                        if (false == wlan_iface_guard.owns_lock())
                        {
                            return ESP_ERR_NOT_ALLOWED;
                        }

                        esp_wifi_disconnect();

                        wlan_interface.sta_stop_event.store(0);
                        esp_wifi_stop();

                        /* Wait a bit for STA_STOP confirmation, but do not block for longer than 100ms */
                        uint16_t sta_stop_timeout = 0;
                        for(uint16_t sta_stop_timeout = 0; sta_stop_timeout < sta_stop_event_timeout_ms; sta_stop_timeout++)
                        {
                            if(wlan_interface.sta_stop_event != 0)
                            {
                                break;
                            }
                            vTaskDelay(sta_stop_poll_cycle_ms/portTICK_PERIOD_MS);
                        }

                        return ((sta_stop_timeout + 1) == sta_stop_event_timeout_ms) ? ESP_OK : ESP_FAIL;
                    };

                    esp_err_t res = disconnect_stop_sta();
                    if(ESP_OK != res)
                    {
                        ESP_LOGW(NETWORK::Wlan::network_tag, "esp disconnect/ stop failed with status: %s", esp_err_to_name(res));
                    }

                    wlan_interface.set_wlan_state(Wlan::wlan_state_t::INTERFACE_DOWN);
                    break;
                }

                case Wlan::wlan_state_t::AP_STARTING:
                {

                    wifi_config_t& provisioning_config = Wlan::provisioning_ap_config;


                    auto configure_a_start_ap = [&provisioning_config]() -> esp_err_t {
                        std::unique_lock<std::mutex> wlan_iface_guard(Wlan::wifi_driver_mutex, std::try_to_lock);
                        if (false == wlan_iface_guard.owns_lock())
                        {
                            return ESP_FAIL;
                        }

                        esp_netif_create_default_wifi_ap();

                        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
                        esp_err_t res = esp_wifi_init(&cfg);

                        res = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &(Wlan::network_event_handler), nullptr, nullptr);

                        Wlan::Wlan_access_point espap_provisioning_wlan = get_esp_ap_provisioning_credentials();

                        /* but actually change the AP credentials to the ones in network_credentials.h */
                        snprintf((char*)provisioning_config.ap.ssid, sizeof(provisioning_config.ap.ssid), "%s", espap_provisioning_wlan.ssid);
                        snprintf((char*)provisioning_config.ap.password, sizeof(provisioning_config.ap.password), "%s", espap_provisioning_wlan.passwd);
                        provisioning_config.ap.ssid_len = strlen((char*)provisioning_config.ap.ssid);

                        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
                        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &provisioning_config));
                        ESP_ERROR_CHECK(esp_wifi_start());

                        esp_netif_ip_info_t ip_info;
                        esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");

                        // esp_netif_ip_info_t ip;
                        // IP4_ADDR(&ip.ip, 192,168,1,1);
                        // IP4_ADDR(&ip.gw, 192,168,1,1);
                        // IP4_ADDR(&ip.netmask, 255,255,255,0);

                        // esp_netif_dhcps_stop(ap_netif);
                        // esp_netif_set_ip_info(ap_netif, &ip);
                        // esp_netif_dhcps_start(ap_netif);

                        if (ap_netif &&
                            esp_netif_get_ip_info(ap_netif, &ip_info) == ESP_OK)
                        {
                            ESP_LOGI("wifi_AP","AP IP: " IPSTR, IP2STR(&ip_info.ip));
                        }
                        
                        return ESP_OK;
                    };

                    configure_a_start_ap();
                    ESP_LOGI("wifi_AP", "wifi_init_softap finished. SSID:%s password:%s channel:%d", provisioning_config.ap.ssid, provisioning_config.ap.password, provisioning_config.ap.channel);

                    wlan_interface.set_wlan_state(Wlan::wlan_state_t::AP_ACTIVE_RDY);
                    break;
                }

                case Wlan::wlan_state_t::AP_ACTIVE_RDY:
                {
                    /* Do nothing basically */
                    if(Wlan::wlan_control_t::AP_ENABLE != wlan_control_command)
                    {
                        /*wlan_interface.set_wlan_state(Wlan::wlan_state_t::STA_REQUEST_DISCONNECT);*/
                    }
                    
                    break;
                }

                default:
                {
                    /* something's not right, I can feel it. */
                    wlan_interface.set_wlan_state(Wlan::wlan_state_t::_UNDEFINED);
                    break;
                }
            }

//#define NETWORK_SCAN_EN
#ifdef NETWORK_SCAN_EN
            /* if enabled, run promiscous network scan to see how crowded is the space */
            if(wlan_interface.scan_period_counter < (WIFI_NETWORK_STATISTICS_SCAN_PERIOD_SEC/WIFI_CONNECTION_CHECK_DELAY_SEC))
            {
                wlan_interface.scan_period_counter++;
            }
            else
            {
                
                wlan_interface.scan_period_counter = 0;
                
                switch(wlan_iface_status){
                    case Wlan::wlan_state_t::INTERFACE_DOWN:
                    case Wlan::wlan_state_t::STA_CONNECTION_ESTABLISHED:
                    case Wlan::wlan_state_t::STA_CONNECTED_RDY:
                    {
                        auto ap_fast_scan = [](){
                            std::unique_lock<std::mutex> wlan_iface_guard(Wlan::wifi_driver_mutex, std::try_to_lock);
                            if (false == wlan_iface_guard.owns_lock())
                            {
                                return ESP_FAIL;
                            }

                            switch(Wlan::scan_state.load())
                            {
                                case Wlan::scan_state_t::IDLE:
                                {
                                    esp_wifi_set_promiscuous_rx_cb(&Wlan::wlan_promiscuous_handler);
                                    esp_wifi_set_promiscuous_filter(&(Wlan::data_pkt_mask));
                                    esp_wifi_set_promiscuous(true);

                                    ESP_LOGW(NETWORK::Wlan::network_tag, "Network scan start.");
                                    esp_err_t res = esp_wifi_scan_start(&Wlan::ap_scan_config, false);
                                    Wlan::scan_state.store(Wlan::scan_state_t::SCANNING);
                                    break;
                                }
                                case Wlan::scan_state_t::SCANNING:
                                {
                                    /* Do nothing, wait for SCAN_DONE event */
                                    break;
                                }
                                case Wlan::scan_state_t::DONE:
                                {
                                    /* Print results and return */
                                    ESP_LOGW(NETWORK::Wlan::network_tag, "Network scan done.");
                                    wlan_interface.print_scanned_aps();
                                    esp_wifi_set_promiscuous(false);

                                    Wlan::scan_state.store(Wlan::scan_state_t::IDLE);
                                    break;
                                }
                            }

                            return ESP_OK;
                        };

                        ap_fast_scan();
                        wlan_interface.process_sniff_devices();

                        
                        /*Wlan::sniffer_print_task();*/
                            
                        /* separate, run promiscous scan or run regular AP scan. */
                        break;
                    }
                    default:
                    {
                        ESP_LOGW(NETWORK::Wlan::network_tag, "Current wlan_interface_state does not support scanning.");
                        break;
                    }
                }
            }
#endif /* NETWORK_SCAN_EN */

            Wlan::wifi_ext_task_inhibit_flag = false;
            vTaskDelay((10) / portTICK_PERIOD_MS);
            Wlan::wifi_ext_task_inhibit_flag = true;
        }  
}

} /* NETWORK */


