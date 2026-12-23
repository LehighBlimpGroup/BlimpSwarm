// ESP-NOW radio (callback types of the Arduino core 2.x).
#pragma once
#include <Arduino.h>
typedef int esp_err_t;
enum { ESP_OK = 0, ESP_ERR_ESPNOW_NOT_INIT = 0x3065, ESP_ERR_ESPNOW_ARG, ESP_ERR_ESPNOW_NO_MEM,
       ESP_ERR_ESPNOW_FULL, ESP_ERR_ESPNOW_NOT_FOUND, ESP_ERR_ESPNOW_INTERNAL, ESP_ERR_ESPNOW_EXIST, ESP_ERR_ESPNOW_IF };
typedef enum { ESP_NOW_SEND_SUCCESS = 0, ESP_NOW_SEND_FAIL } esp_now_send_status_t;
typedef struct { uint8_t peer_addr[6]; uint8_t channel; bool encrypt; } esp_now_peer_info_t;
typedef void (*esp_now_recv_cb_t)(const uint8_t*, const uint8_t*, int);
typedef void (*esp_now_send_cb_t)(const uint8_t*, esp_now_send_status_t);
esp_err_t esp_now_init();
esp_err_t esp_now_deinit();
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb);
esp_err_t esp_now_register_send_cb(esp_now_send_cb_t cb);
esp_err_t esp_now_send(const uint8_t* mac, const uint8_t* data, size_t n);
esp_err_t esp_now_add_peer(const esp_now_peer_info_t* peer);
esp_err_t esp_now_del_peer(const uint8_t* mac);
