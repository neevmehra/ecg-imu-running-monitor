#define DEBUG1

#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <stdio.h>
#include <string.h>

#define RDY_PIN 2
#define SERIAL_BAUD 9600
#define SER_BUF_LEN 256

char eid[20] = "rfa482";
char ssid[64] = "REPLACE_WIFI_SSID";
char password[64] = "REPLACE_WIFI_PASSWORD";
char mqtt_broker[32] = "192.168.1.10";
char mqtt_port_text[8] = "1883";
int mqtt_port = 1883;

char status_topic[64];
char topic_buffer[64];
char ser_buf[SER_BUF_LEN];
char command_buf[100];

const char *subscribe_suffix = "/w2b";
const char *topic_suffixes[] = {
  "/heartRate",
  "/signalQuality",
  "/ecgRaw",
  "/ecgFiltered",
  "/accelX",
  "/accelY",
  "/accelZ",
  "/gyroX",
  "/gyroY",
  "/gyroZ",
  "/posture",
  "/motion"
};

WiFiClient espClient;
PubSubClient client(espClient);

int get_next_token(char *dest, char *src, const char *delim) {
  static char *last_src;
  if (src != NULL) {
    last_src = src;
  }
  if ((dest == NULL) || (last_src == NULL) || (last_src[0] == 0x00)) {
    return 1;
  }
  while (true) {
    if (last_src[0] == 0x00) {
      break;
    }
    if (strchr(delim, last_src[0]) == NULL) {
      dest[0] = last_src[0];
      dest++;
      last_src++;
    } else {
      dest[0] = 0x00;
      last_src[0] = 0x00;
      last_src++;
      break;
    }
  }
  return 0;
}

void publishStatus(const char *message) {
  snprintf(status_topic, sizeof(status_topic), "%s/status", eid);
  client.publish(status_topic, message, true);
}

void publishField(const char *suffix, const char *value) {
  snprintf(topic_buffer, sizeof(topic_buffer), "%s%s", eid, suffix);
  client.publish(topic_buffer, value, true);
}

void setupWifi(void) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  #ifdef DEBUG1
    Serial.println("Connecting to WiFi");
  #endif

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    #ifdef DEBUG1
      Serial.print(".");
    #endif
  }

  #ifdef DEBUG1
    Serial.println();
    Serial.println("WiFi connected");
    Serial.println(WiFi.localIP());
  #endif
}

void callback(char *topic, byte *payload, unsigned int length) {
  unsigned int i;
  if (length >= sizeof(command_buf)) {
    length = sizeof(command_buf) - 1;
  }
  for (i = 0; i < length; i++) {
    command_buf[i] = (char)payload[i];
  }
  command_buf[length] = '\0';
  Serial.println(command_buf);
}

void mqttReconnect(void) {
  char subscribe_topic[64];

  while (!client.connected()) {
    String client_id = "esp_";
    client_id += eid;
    client_id += "_";
    client_id += String(ESP.getChipId(), HEX);

    if (client.connect(client_id.c_str())) {
      snprintf(subscribe_topic, sizeof(subscribe_topic), "%s%s", eid, subscribe_suffix);
      client.subscribe(subscribe_topic);
      publishStatus("connected");
    } else {
      delay(1000);
    }
  }
}

void flushTelemetryLine(char *line) {
  char value[16];
  uint8_t i;

  if (strncmp(line, "STATUS,", 7) == 0) {
    publishStatus(line + 7);
    return;
  }

  for (i = 0; i < 12; i++) {
    if (get_next_token(value, (i == 0) ? line : NULL, ",") != 0) {
      return;
    }
    publishField(topic_suffixes[i], value);
  }
}

void pollTm4cSerial(void) {
  static int bufpos = 0;
  while (Serial.available() > 0) {
    char inchar = Serial.read();
    if (inchar == '\n') {
      ser_buf[bufpos] = '\0';
      if (bufpos > 0) {
        flushTelemetryLine(ser_buf);
      }
      memset(ser_buf, 0, sizeof(ser_buf));
      bufpos = 0;
    } else if (bufpos < (SER_BUF_LEN - 1)) {
      ser_buf[bufpos++] = inchar;
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(RDY_PIN, OUTPUT);
  digitalWrite(RDY_PIN, LOW);

  mqtt_port = atoi(mqtt_port_text);
  setupWifi();
  client.setServer(mqtt_broker, mqtt_port);
  client.setCallback(callback);
  mqttReconnect();
  digitalWrite(RDY_PIN, LOW);
}

void loop() {
  if (!client.connected()) {
    mqttReconnect();
  }
  pollTm4cSerial();
  client.loop();
}
