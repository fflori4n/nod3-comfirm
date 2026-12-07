#include "esp_log.h"
#include "esp_event.h"
#include "websoc_credentials.h"

constexpr char *ha_websoc_log_tag{COLOR_GRAY "HAWEBSOC" COLOR_WHITE};
constexpr uint16_t request_txrxbuffer_len{1024};
static char tx_wstext_buffer[request_txrxbuffer_len];

constexpr size_t ha_minimum_response_len{sizeof("{\"type\":\"auth_ok\",\"ha_version\":\"2026.9.3\"}")/sizeof(char)};

typedef struct {    
    uint8_t op_code;
    size_t data_len;
    size_t payload_offset;                 
    char rx_buffer[1024];

    size_t expected_len = 0;
    size_t received_len = 0;
    bool assembling = false;
  } esp_websocket_rx_data_t;

  QueueHandle_t websoc_rx_data_queue;
  esp_websocket_rx_data_t rx_packet;
  esp_websocket_rx_data_t rx_packet_analized;
  
  enum class websoc_status_t
  {
    websoc_sts_not_initialized = 0,
    websoc_sts_not_connected,
    websoc_sts_connected,
    websoc_sts_connected_authed
  };

  std::atomic<websoc_status_t> socket_status; /* TODO: To atomic or not to? hmm... */
  static inline std::mutex ws_event_hanler_mutex{};
  
class Homeassistant_websocket
{

public:
  /* NOTE: TODO: server will disconnect the client in case the JSON is invalid, it will show up as an error on server side, but client will not be notified, or at least I am not sure how it will be. */
  char* ha_websoc_header_template = "{\"id\":%%d,\"type\":\"call_service\",\"domain\":\""HA_INTEGRATION_DOMAIN"\",\"service\":\""HA_DEVICE_NAME".set_values\",\"service_data\":{%s}, \"return_response\": "HA_USE_RETRESPONSE"}";

private:
  static constexpr const char *ha_websoc_endpoint{CRED_WEBSOCK_URL};
  static constexpr const char *ha_websoc_token{CRED_WEBSOCK_HA_TOKEN};
  static constexpr const char *ha_websoc_task_name{};
  static constexpr const char *ha_websoc_auth_template{"{\"type\":\"auth\",\"access_token\":\"%s\"}"};
  static constexpr const char *ha_websoc_ping_template{"{\"id\":%d,\"type\":\"ping\"}"};
  static constexpr const char *const dbgResultLabels[] = {"Response "COLOR_GREEN"OK"COLOR_GRAY, "Response "COLOR_RED"NEGATIVE"COLOR_GRAY, COLOR_RED"TIMEOUT"COLOR_GRAY, COLOR_RED"ERROR"COLOR_GRAY};

  static constexpr uint16_t poll_rx_buffer_ms{50};

public:
  
  static inline constexpr esp_websocket_client_config_t default_websocket_config = {
    .uri = ha_websoc_endpoint,
    .disable_auto_reconnect = true,
    .task_name = HAWS_TASK_NAME,
    .pingpong_timeout_sec = 60,
    .disable_pingpong_discon = false,
    .network_timeout_ms = 5000,
  };

  esp_websocket_client_config_t websocket_cfg = {};
  esp_websocket_client_handle_t websoc_client_handle;
  bool websoc_init_completed = false;
  uint16_t request_id = 1; /* this will be added into each JSON payload so HA can add it to response, has to be incremented with each msg sent */

private:

  static const char* op_code_dbg(uint8_t op_code) {

    static const std::array<const char*, 7> op_code_strings{
      "OP_COUNT",
      "OP_TEXT",
      "OP_BINARY",
      "OP_CON_CLOSE",
      "OP_PING",
      "OP_PONG",
      "OP_UNKNOWN"
    };

    return (op_code < 6) ? op_code_strings[op_code] : op_code_strings[6];
  }
  static void event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data);

  
  esp_err_t connect(void);
  esp_err_t waitForResponse(const char* positiveRespKey,const char* negativeRespKey, uint16_t timeout, uint16_t expected_resp_id, bool clear_rx_queue);
  esp_err_t ws_send_text(esp_websocket_client_handle_t client, const char *data, int len, TickType_t timeout);

public:
  Homeassistant_websocket(void)
  {
    websoc_rx_data_queue = xQueueCreate(1, sizeof(esp_websocket_rx_data_t));
  }
  esp_err_t init(void);
  esp_err_t send_text(char *tx_text, char *positive_response_key, char *negative_response_key, uint16_t response_timeout_ms, uint8_t reattempt_send, uint16_t pause_after_attempt);
  esp_err_t ping(uint8_t numberOfRetries, uint16_t pauseBetweenRetries);
  esp_err_t disconnect(void);
  esp_err_t connectAndAuthSocket(uint8_t numberOfRetries, uint16_t pauseBetweenRetries);

  /* @TODO: find better place for this method, very loosely related to websocket*/
  static esp_err_t sensor_report_period_rdy(time_t &now_unix, time_t &last_report_unix, const time_t &report_period_sec, bool set_last_report = true)
  {

    esp_err_t res = ESP_FAIL;

    if (0 != now_unix)
    {

      if (0 == last_report_unix)
      {
        if (now_unix >= report_period_sec)
        {
          last_report_unix = (now_unix - report_period_sec);
        }
        res = ESP_OK;
      }

      if ((now_unix - last_report_unix) >= report_period_sec)
      {
        /* not just checking, but intend to send it, setting the new send time: last_report_unix*/
        if (true == set_last_report)
        {
          last_report_unix = now_unix;
        }
        res = ESP_OK;
      }
    }
    return res;
  }
};