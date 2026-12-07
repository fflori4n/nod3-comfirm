#include "ha_websocket.h"

void Homeassistant_websocket::event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
  constexpr time_t lock_attempt_timeout_ms{40};
  constexpr time_t islocked_poll_ms{5};

  std::unique_lock<std::mutex> ws_event_lock(ws_event_hanler_mutex,std::defer_lock);

    for(uint16_t i = 0; !ws_event_lock.try_lock() && i < (lock_attempt_timeout_ms / islocked_poll_ms); ++i)
    {
        vTaskDelay(pdMS_TO_TICKS(islocked_poll_ms));
    }

    if (ws_event_lock.owns_lock())
    {
      esp_websocket_event_data_t *data = (esp_websocket_event_data_t *)event_data;
      websoc_status_t ws_status = socket_status.load();

      switch (event_id)
      {
        case WEBSOCKET_EVENT_ERROR:
          ESP_LOGW(ha_websoc_log_tag, "EVENT_ERROR");
          break;

        case WEBSOCKET_EVENT_CONNECTED:
          xQueueReset(websoc_rx_data_queue);
          ESP_LOGI(ha_websoc_log_tag, "EVENT_CONNECTED");
          /* TODO: This part is polled, instead of using this logic, maybe later change it back.*/
          ws_status = socket_status.load();
          for (uint8_t i = 0; i < 50; i++)
          {
            if (true == socket_status.compare_exchange_weak(ws_status, websoc_status_t::websoc_sts_connected))
            {
              break;
            }
          }
          /* TODO: silent failure, set er flag */
          break;

        case WEBSOCKET_EVENT_DISCONNECTED:
          ESP_LOGI(ha_websoc_log_tag, "EVENT_DISCONNECTED");

          ws_status = socket_status.load();
          for (uint8_t i = 0; i < 50; i++)
          {
            if (true == socket_status.compare_exchange_weak(ws_status, websoc_status_t::websoc_sts_not_connected))
            {
              break;
            }
          }
          /* TODO: silent failure */
          break;

        case WEBSOCKET_EVENT_CLOSED:
          ESP_LOGI(ha_websoc_log_tag, "EVENT_CLOSED");

          ws_status = socket_status.load();
          for (uint8_t i = 0; i < 50; i++)
          {
            if (true == socket_status.compare_exchange_weak(ws_status, websoc_status_t::websoc_sts_not_connected))
            {
              break;
            }
          }

          /* TODO: silent failure */
          break;

        case WEBSOCKET_EVENT_DATA:
          {
            #define WS_MAX_PAYLOAD_SIZE 1024

            /* Drop any incoming packet that is containse zero payload or not OP TEXT or OP CONTINUATION type frame*/
            if (data->data_len == 0 || (data->op_code != 1 && data->op_code != 0)) {
              break;
            }

            /* if offset is 0, this is the start of a new frame, not a fragment */
            if (data->payload_offset == 0)
            {

              rx_packet.op_code = data->op_code;
              rx_packet.expected_len = data->payload_len;
              rx_packet.received_len = 0;
              rx_packet.assembling = true;

              if (rx_packet.expected_len > WS_MAX_PAYLOAD_SIZE)
              {
                ESP_LOGW(ha_websoc_log_tag, "Payload too large: %u",(unsigned)rx_packet.expected_len);
                rx_packet.assembling = false;
                break;
              }
            }

            if (!rx_packet.assembling || data->payload_offset != rx_packet.received_len || data->data_len > rx_packet.expected_len - rx_packet.received_len)
            {
              ESP_LOGW(ha_websoc_log_tag, "Invalid WebSocket fragment");
              rx_packet.assembling = false;
              rx_packet.received_len = 0;
              break;
            }

            // Copy fragment.
            memcpy(rx_packet.rx_buffer + rx_packet.received_len, data->data_ptr, data->data_len);
            rx_packet.received_len += data->data_len;

            // Complete message.
            if (rx_packet.received_len == rx_packet.expected_len)
            {
              rx_packet.data_len = rx_packet.expected_len;
              rx_packet.payload_offset = 0;
              rx_packet.rx_buffer[rx_packet.data_len] = '\0';

              if (xQueueSend(websoc_rx_data_queue, &rx_packet, 0) != pdPASS)
              {
                ESP_LOGW(ha_websoc_log_tag, "RX queue full, message dropped");
              }
              memset(rx_packet.rx_buffer, '\0', 1024);
              rx_packet.assembling = false;
              rx_packet.received_len = 0;
            }
          }
          break;
      }
    }
    else
    {
      ESP_LOGE(ha_websoc_log_tag, "WS event handler couln not lock mutex. events dropped.");
    }
}

esp_err_t Homeassistant_websocket::ws_send_text(esp_websocket_client_handle_t client, const char *data, int len, TickType_t timeout)
{
  if(data == nullptr)
  {
    return ESP_ERR_INVALID_ARG;
  }

  if(len < 0)
  {
    return ESP_ERR_INVALID_SIZE;
  }

  if ( websoc_status_t::websoc_sts_connected > socket_status.load()) {
    ESP_LOGW(ha_websoc_log_tag, COLOR_GRAY "\tTX:" COLOR_WHITE "ABORTED. WEBSOC IS NOT CONNECTED");
    return ESP_ERR_INVALID_STATE;
  } 

  /* Send data from rxtx buff*/
  uint16_t send_time_ms = esp_timer_get_ms();
  const size_t numof_tx_data = esp_websocket_client_send_text(client, data, len, timeout);
  send_time_ms = esp_timer_get_ms() - send_time_ms;

  const esp_err_t send_result = (numof_tx_data == len) ? ESP_OK : ESP_FAIL;

  ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tTX:[%-8s | %4d/%4d bytes] %-17s, elapsed: %ldms" COLOR_WHITE, Homeassistant_websocket::op_code_dbg(1), numof_tx_data, len, esp_err_to_name(send_result), send_time_ms);
  ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tTX:" COLOR_WHITE "%s", tx_wstext_buffer);

  return send_result;
}

esp_err_t Homeassistant_websocket::waitForResponse(const char *positiveRespKey, const char *negativeRespKey, uint16_t timeout = 5000, uint16_t expected_resp_id = 0, bool clear_rx_queue = true)
{
  esp_err_t result = ESP_ERR_TIMEOUT;
  uint16_t resp_start_time = esp_timer_get_ms();
  uint16_t responseTime = 0;

  uint8_t numof_processed = 0;
  uint8_t numof_id_missmatch = 0;

  if(true == clear_rx_queue)
  {
    xQueueReset(websoc_rx_data_queue); /*@NOTE: Workaround, this is a load bearing buffer clear, if junk is left in the queue, it will mess up the auth echange which does not use "id"= identifiers*/
  }
  
  /*"id":7*/
  char key_reponse_id[30] = {'\0'};
  snprintf(key_reponse_id, 40, "\"id\":%d", expected_resp_id);

  do
  {
    if (xQueueReceive(websoc_rx_data_queue, &rx_packet_analized, ((timeout - responseTime)/portTICK_PERIOD_MS)) == pdPASS)
    {
      if(numof_processed != 0xFF){numof_processed++;}
      /* @NOTE: if we are in unauthed state, expected id=0 -> do search for "id"=xyz substring */ 
      /*        otherwise -> do search for "id"=expected_resp_id, so that only the next response is evaluated */ 
      if ((0u == expected_resp_id) || (strstr(rx_packet_analized.rx_buffer, key_reponse_id) != NULL)) 
      {
        if ((positiveRespKey != NULL) && (strstr(rx_packet_analized.rx_buffer, positiveRespKey) != NULL))
        {
          result = ESP_OK;
        }
        if ((negativeRespKey != NULL) && (strstr(rx_packet_analized.rx_buffer, negativeRespKey) != NULL))
        {
          result = ESP_FAIL;
        }
      }
      else
      {
        if(numof_id_missmatch != 0xFF){numof_id_missmatch++;}
      }
    }
    responseTime = (esp_timer_get_ms() - resp_start_time);

  } while ((ESP_OK != result) && ( responseTime < timeout));

  switch(result){
    case ESP_OK:
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:[%-8s |%4d bytes] "COLOR_GREEN"%-17s"COLOR_WHITE", [PROC: %d, ID_ER: %d] elapsed: %ldms" COLOR_WHITE, op_code_dbg(rx_packet_analized.op_code), rx_packet_analized.data_len, esp_err_to_name(result), numof_processed, numof_id_missmatch, responseTime);
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:" COLOR_WHITE "%s", rx_packet_analized.rx_buffer);
      break;
    case ESP_FAIL:
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:[%-8s |%4d bytes] "COLOR_RED"%-17s"COLOR_WHITE", [PROC: %d, ID_ER: %d] elapsed: %ldms" COLOR_WHITE, op_code_dbg(rx_packet_analized.op_code), rx_packet_analized.data_len, esp_err_to_name(result), numof_processed, numof_id_missmatch, responseTime);
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:" COLOR_WHITE "%s", rx_packet_analized.rx_buffer);
      break;
    case ESP_ERR_TIMEOUT:
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:[%-8s |%4d bytes] "COLOR_RED"%-17s"COLOR_WHITE", [PROC: %d, ID_ER: %d] elapsed: %ldms" COLOR_WHITE, op_code_dbg(rx_packet_analized.op_code), rx_packet_analized.data_len, esp_err_to_name(result), numof_processed, numof_id_missmatch, responseTime);
      if(numof_processed != 0)
      {
        ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:" COLOR_WHITE "%s", rx_packet_analized.rx_buffer);
      }
      break;
    default:
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:[%-8s |%4d bytes] %-17s, [PROC: %d, ID_ER: %d] elapsed: %ldms" COLOR_WHITE, op_code_dbg(rx_packet_analized.op_code), rx_packet_analized.data_len, esp_err_to_name(result), numof_processed, numof_id_missmatch, responseTime);
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "\tRX:" COLOR_WHITE "%s", rx_packet_analized.rx_buffer);
      break;
  }

  return result;
}

esp_err_t Homeassistant_websocket::init(void)
{
  esp_err_t res = ESP_OK;

  if (websoc_status_t::websoc_sts_not_initialized == socket_status.load())
  {
      if(nullptr == websoc_client_handle)
      {
          websoc_client_handle = esp_websocket_client_init(&default_websocket_config);

          if (websoc_client_handle != nullptr)
          {
            /* create event handler, note that this should only be called once, when init is finished websoc is initialized until next MCU reboot. */
            res = esp_websocket_register_events(websoc_client_handle, WEBSOCKET_EVENT_ANY, this->event_handler, (void *)websoc_client_handle);
          }
          else
          {
            ESP_LOGW(ha_websoc_log_tag, "esp_websocket_client_init failed.");
            res = ESP_FAIL;
          }
      }
      else
      {
        /* NOTE: client handle might point to a healthy driver, but it is unexpected for it to not be null, so throw error to be safe */
        ESP_LOGW(ha_websoc_log_tag, "client handle is not nullptr, do not change it. skipping.");
        res = ESP_FAIL;
      }

      if(ESP_OK == res)
      {
        ESP_LOGW(ha_websoc_log_tag, "websocket init completed.");
        socket_status.store(websoc_status_t::websoc_sts_not_connected);
      }
  }
  else
  {
    /* NOTE: Let it slide, most likely caller is interested if it is initialized, report initialize but don't change socket_status, this could be a source for errors though */
    ESP_LOGW(ha_websoc_log_tag, "socket status shows already initialized. skipping.");
    res = ESP_OK; 
  }

  return res;
}

esp_err_t Homeassistant_websocket::connect(void)
{

  esp_err_t res = ESP_OK;
  uint16_t connect_time_ms = 0;
  constexpr uint16_t connection_attempt_timeout_ms{10000};
  constexpr uint16_t connection_attempt_pause{5 / portTICK_PERIOD_MS};

  const websoc_status_t socket_sts = socket_status.load();

  if((websoc_status_t::websoc_sts_connected <= socket_sts) && (true == esp_websocket_client_is_connected(websoc_client_handle)))
  {
    return ESP_OK;
  }
  
  if(websoc_status_t::websoc_sts_not_initialized == socket_sts)
  {
    return ESP_ERR_INVALID_STATE;
  }
  
  if (websoc_status_t::websoc_sts_not_connected == socket_sts)
  {
    connect_time_ms = esp_timer_get_ms();
    (void)esp_websocket_client_stop(websoc_client_handle); /* NOTE: this is safe to use even if client was never started */

    res = esp_websocket_client_start(websoc_client_handle);
    if (ESP_OK != res)
    {
      return ESP_ERR_INVALID_STATE;
    }

    for (uint16_t i = 0; (i < (connection_attempt_timeout_ms / connection_attempt_pause)); i++)
    {
      /* NOTE: for some reason CONNECTED_EVENT changes faster than internal ESP_IDF internal variable to check if ws is connected, so this is a workaround for that */
      if(websoc_status_t::websoc_sts_connected <= socket_status.load() && (true == esp_websocket_client_is_connected(websoc_client_handle)))
      {
        ESP_LOGW(ha_websoc_log_tag, "Connected.");
        break; 
      }
      vTaskDelay(connection_attempt_pause);
    }

    if (websoc_status_t::websoc_sts_connected > socket_status.load())
    {
      ESP_LOGW(ha_websoc_log_tag, "Failed to connect.");
      (void)esp_websocket_client_stop(websoc_client_handle);
      socket_status = websoc_status_t::websoc_sts_not_connected;
      res = ESP_ERR_TIMEOUT;
    }
    else
    {
      res = ESP_OK;
    }
  }

  connect_time_ms = esp_timer_get_ms() - connect_time_ms;
  ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "CONNECT: %-17s, elapsed: %ldms" COLOR_WHITE, esp_err_to_name(res), connect_time_ms);

  return res;
}

esp_err_t Homeassistant_websocket::disconnect(void){

    esp_err_t res = ESP_FAIL;

    if(socket_status >= websoc_status_t::websoc_sts_connected){
      esp_websocket_client_stop(websoc_client_handle);
      socket_status = websoc_status_t::websoc_sts_not_connected;
      res = ESP_OK;
    }

    return res;
  }

esp_err_t Homeassistant_websocket::connectAndAuthSocket(uint8_t numberOfRetries = 3, uint16_t pauseBetweenRetries = 12000)
  {
    esp_err_t res = ESP_OK;
    websoc_status_t websoc_state = socket_status.load();

    if (websoc_status_t::websoc_sts_connected_authed == websoc_state)
    {
      ESP_LOGI(ha_websoc_log_tag, "connected. ready to send.");
      return ESP_OK;
    }

    /* Continue with connecting and authing the socket */
    /* first check if websoc was initialized (makes sense to do before connecting STA)*/
    if (websoc_status_t::websoc_sts_not_initialized == websoc_state)
    {
      ESP_LOGE(ha_websoc_log_tag, "not initialized");
      return ESP_ERR_INVALID_STATE;
    }

    if(false == wlan_interface.is_sta_connected())
    {
      ESP_LOGW(ha_websoc_log_tag, "Websoc unable to connect, because wlan is not connected");
      return ESP_ERR_WIFI_BASE;
    }

    /* Check if websoc is connected, if not try and connect */
    if (websoc_status_t::websoc_sts_connected != websoc_state)
    {
      ESP_LOGE(ha_websoc_log_tag, "not connected");
      if (ESP_OK != this->connect())
      {
        ESP_LOGE(ha_websoc_log_tag, "websocket failed to connect.");
        return res;
      }
    }

    websoc_state = socket_status.load();

    /* if not authed (but connected), do the auth */
    if(websoc_state == websoc_status_t::websoc_sts_connected && (true == esp_websocket_client_is_connected(websoc_client_handle)))
    {
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "AUTH:" COLOR_WHITE);
      /* Prepare the auth request payload and put it into rxtx buff */
      const size_t len = snprintf(tx_wstext_buffer, request_txrxbuffer_len, ha_websoc_auth_template, ha_websoc_token);

      if (len < 0 || len >= request_txrxbuffer_len)  /* TODO: move check inside send_text*/
      {
        ESP_LOGE(ha_websoc_log_tag, "Authentication copy to buff failed");
        return ESP_ERR_INVALID_SIZE;
      }

      auto authenticate_ha_websoc = [this, &len]() -> esp_err_t
      {

        /* Wait for server welcome message because auth process does not use "id"= and can mix frames at fast speeds, welcome message will be sent immediatelly, but worst case scenario is 10 seconds, after that client will be disconnected in all cases if not authed*/
        if(ESP_OK != waitForResponse(HA_WELCOME_MESSAGE_KEY, nullptr, 12000, 0, false))
        {
          ESP_LOGW(ha_websoc_log_tag, "\tDid not get expected welcome frame from HA endpoint.");
          return ESP_FAIL;
        }

        const esp_err_t send_result = ws_send_text(websoc_client_handle, tx_wstext_buffer, len, pdMS_TO_TICKS(100));
        
        if (send_result != ESP_OK)
        {
          ESP_LOGW(ha_websoc_log_tag, "esp_websocket_client_send_text returned error");
          return send_result;
        }

        return waitForResponse(HA_AUTH_ACCEPTED_KEY, HA_AUTH_REJECTED_KEY, 10000);
      };

      for (uint16_t i = 0; i < numberOfRetries; i++)
      {
        res = authenticate_ha_websoc();

        if(ESP_OK == res)
        {
          break;
        }
        vTaskDelay(pdMS_TO_TICKS(pauseBetweenRetries));
      }

      if(ESP_OK == res)
      {
        request_id = 1;
        socket_status.store(websoc_status_t::websoc_sts_connected_authed);
        ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "AUTH: %s", esp_err_to_name(res), COLOR_WHITE);
      }
      else
      {
        if(true == esp_websocket_client_is_connected(websoc_client_handle))
        {
          /* Stop and destroy previous connection */
          /* esp_websocket_client_destroy(websoc_client_handle); */
          (void)esp_websocket_client_stop(websoc_client_handle);
        }
        socket_status.store(websoc_status_t::websoc_sts_not_connected);
        res = ESP_FAIL;
        ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "AUTH: %s", esp_err_to_name(res), COLOR_WHITE);
        vTaskDelay(pauseBetweenRetries / portTICK_PERIOD_MS);
      }
    }

    return res;
  }

 esp_err_t Homeassistant_websocket::send_text(char* tx_text, char* positive_response_key, char* negative_response_key, uint16_t response_timeout_ms = 500, uint8_t reattempt_send = 3, uint16_t pause_after_attempt = 1500){

    esp_err_t res = ESP_ERR_TIMEOUT;

    if(websoc_status_t::websoc_sts_connected_authed == socket_status)
    {
      ESP_LOGI(ha_websoc_log_tag, COLOR_GRAY "SEND OP_TEXT:" COLOR_WHITE);
      for (uint16_t i = 0; ((res != ESP_OK) && (i < reattempt_send)); i++)
      {

          
          auto wait_for_netiface_rdy = [&]() { /* wait_clear_to_send(void) */

            constexpr uint16_t wait_timeout_ms{1000};
            constexpr uint16_t network_CTS_poll_ms{50};
            esp_err_t res = ESP_FAIL;

            for (uint16_t i = 0; (i < (wait_timeout_ms / network_CTS_poll_ms)); i++)
            {
              if(true == wlan_interface.is_sta_connected())
              {
                res = ESP_OK;
                break;
              }
              vTaskDelay(network_CTS_poll_ms / portTICK_PERIOD_MS);
            }

            return res;
          };

          if(ESP_OK != wait_for_netiface_rdy())
          {
              ESP_LOGW(ha_websoc_log_tag, "Network no clear to send!");
              continue;
          }

          /* @TODO: refactor this later!! construct the frame */
          memset(tx_wstext_buffer, '\0', request_txrxbuffer_len);
          /* TODO: check if str has %d and only one %d to add request id + check if text is longer than what buffer can accept*/
          uint16_t len = snprintf(tx_wstext_buffer, request_txrxbuffer_len, tx_text, request_id);
          request_id++;
          const esp_err_t send_result = ws_send_text(websoc_client_handle, tx_wstext_buffer, len, (100 / portTICK_PERIOD_MS));

          if(ESP_OK == send_result)
          {
            res = waitForResponse(positive_response_key, negative_response_key, response_timeout_ms, (request_id - 1));
          }
          else
          {
            /* check if disconnected */
            if(false == esp_websocket_client_is_connected(websoc_client_handle))
            {
              socket_status = websoc_status_t::websoc_sts_not_connected;
            }
          }
          /* TODO: add pause after failed attempt*/
      } 
    }
    else
    {
      ESP_LOGE(ha_websoc_log_tag, COLOR_GRAY "SEND OP_TEXT:"COLOR_WHITE" ABORT: websocket is not connected or authenticated");
      res = ESP_FAIL;
    }

    return res;
  }

  esp_err_t Homeassistant_websocket::ping(uint8_t numberOfRetries = 10, uint16_t pauseBetweenRetries = 1500){

    esp_err_t res = ESP_ERR_TIMEOUT;

    if(websoc_status_t::websoc_sts_connected_authed == socket_status){

      for (uint16_t i = 0; ((res != ESP_OK) && (i < numberOfRetries)); i++)
      {

        memset(tx_wstext_buffer, '\0', request_txrxbuffer_len);
        uint16_t len = snprintf(tx_wstext_buffer, request_txrxbuffer_len, ha_websoc_ping_template, request_id);
        request_id++;

        ESP_LOGI(ha_websoc_log_tag, "sending: %s", tx_wstext_buffer);
        const esp_err_t send_result = ws_send_text(websoc_client_handle, tx_wstext_buffer, len, (100 / portTICK_PERIOD_MS));
          

          if(ESP_OK == send_result){
            res = waitForResponse("pong", NULL, 2000);
          }
          else{
            /* send failed, check what is the cause:*/
            /* check if disconnected */
            if(false == esp_websocket_client_is_connected(websoc_client_handle)){
              socket_status = websoc_status_t::websoc_sts_not_connected;
            }
          }
      } 
    }
    else{
      res = ESP_FAIL;
    }

    return res;
  }