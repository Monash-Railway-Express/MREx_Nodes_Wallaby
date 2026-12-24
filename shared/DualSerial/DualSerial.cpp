/**
 * @file DualSerial.cpp
 * @brief Print to both Serial and remote WiFi connection.
 *
 * @details
 * Implements DualSerial class. Drop-in replacement for Serial. Messages printed using DualSerial are pushed to both Serial Monitor and as Server-Sent Events.
 *
 * @author Nhan Nguyen
 *
 * @date 25/12/2026
 *
 * @version 1.1.0
 *
 * @organisation MREX
 */

#include "DualSerial.h"
#include <ArduinoJson.h>

/**
 * @brief Configure and set up serial connections. Includes HardwareSerial::begin() and web server setup.
 *
 * @param baud        Baud rate.
 * @param mode        WiFi connection mode, either WIFI_AP (access point) or WIFI_STA (station).
 * @param ssid        WiFi network SSID.
 * @param passphrase  WiFi network passphrase.
 * @param localIP     IP address of the node.
 * @param gateway     IP address of the gateway, normally the WiFi access point.
 * @param subnet      IP subnet mask.
 */
void DualSerialClass::begin(
  unsigned long baud,
  wifi_mode_t mode=WIFI_MODE_NULL,
  char *ssid="MREx CAN Logger",
  char *passphrase="YesWeCAN",
  IPAddress localIP=DEFAULT_LOCAL_IP,
  IPAddress gateway=DEFAULT_GATEWAY,
  IPAddress subnet=DEFAULT_SUBNET
) {
  if (mode == WIFI_MODE_NULL) {
    if (NODE_ID == loggerID) {
      mode = WIFI_AP;
    } else {
      mode = WIFI_STA;
    }
  }

  WIFI_MODE = mode;
  SSID = ssid;
  PASSPHRASE = passphrase;
  LOCAL_IP = localIP;
  GATEWAY = gateway;
  SUBNET = subnet;

  HardwareSerial::begin(baud);
  WiFi.mode(mode);

  // loopback to support receiving serial messages via webserver
  Serial2.begin(baud);
  gpio_set_direction((gpio_num_t)SOC_RX0, GPIO_MODE_INPUT_OUTPUT_OD);
  esp_rom_gpio_connect_in_signal(SOC_RX0, U0RXD_IN_IDX, false); // DualSerial RX pin -> DualSerial RX signal
  esp_rom_gpio_connect_out_signal(SOC_RX0, U2TXD_OUT_IDX, false, false); // webserver -> Serial2 TX -> DualSerial RX pin

  if (mode == WIFI_AP) {
    WiFi.softAP(ssid, passphrase, 1, 0, 10);
    WiFi.softAPConfig(localIP, gateway, subnet);
  }

  if (mode == WIFI_STA) {
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid, passphrase);
    WiFi.config(localIP, gateway, subnet);
  }

  server.on(
    "/serial",
    HTTP_POST,
    [](AsyncWebServerRequest *request) {}, // onRequest
    nullptr, // onUpload
    [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) { // onBody
      for (int i = 0; i < len; i++) {
        Serial2.write(data[i]); // print without casting to char would give the ASCII decimal numbers
      }
      if (index + len == total) {
        request->send(202);
      }
  });

  server.addHandler(&serial);
  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
  server.begin();
}

size_t DualSerialClass::write(uint8_t c) {
  return write(&c, 1);
}

size_t DualSerialClass::write(const uint8_t *buffer, size_t size) {
  JsonDocument src;
  src.set((const char*) buffer);
  String output;
  serializeJson(src, output);
  serial.send(output.c_str());
  return HardwareSerial::write(buffer, size);
}

DualSerialClass DualSerial(0);