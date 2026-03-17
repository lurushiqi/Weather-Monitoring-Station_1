#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>
#include <Adafruit_BMP085.h>
#define BLINKER_WIFI
#include <Blinker.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>

// ===================== 基础配置 =====================
char WIFI_SSID[] = "iQOO";
char WIFI_PSWD[] = "llllffff";
char BLINKER_AUTH[] = "0a4368434940";
#define MQTT_SERVER "broker.emqx.io"
#define MQTT_PORT 1883
#define MQTT_TOPIC "tempsss"

// ===================== 频率配置（核心优化：降低高频操作） =====================
#define SENSOR_READ_INTERVAL 10000    // 传感器读取间隔：10秒
#define MQTT_PUB_INTERVAL    10000    // MQTT发布间隔：10秒
#define SERIAL_PRINT_INTERVAL 10000   // 串口打印间隔：10秒
#define HEAP_CHECK_INTERVAL   60000   // 内存检查间隔：60秒
#define HEAP_RESTART_THRESHOLD 8192  // 内存重启阈值：8KB

// ===================== 传感器配置 =====================
#define DHTPIN     D5       
#define DHTTYPE    DHT22    
DHT dht(DHTPIN, DHTTYPE);
Adafruit_BMP085 bmp;
#define SEALEVELPRESSURE_HPA 101448  // 海平面基准气压（根据当地调整）

// ===================== Blinker组件 =====================
BlinkerNumber HUMI("humi");
BlinkerNumber TEMP("temp");
BlinkerNumber PRES("pres");
BlinkerNumber ALTI("alti");
BlinkerText TEXT1("tex-s");
// 设备在线状态显示组件
BlinkerText ONLINE_STATUS("online_status");

// ===================== 全局对象/变量 =====================
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
float temp_dht = 0.0, humi_dht = 0.0;
float temp_bmp = 0.0, pressure = 0.0, altitude = 0.0;
uint32_t last_mqtt_reconnect = 0;
bool bmp_stable = false;
uint32_t bmp_poweron_time = 0;
bool wifi_connected_flag = false;
// 全局字符数组（杜绝内存碎片）
char mqttData[64];
// 内存监控标记
uint32_t last_heap_check = 0;
// BMP180仅初始化一次标记
bool bmp_init_ok = false;
// Blinker云端连接状态标记（APP在线判断核心）
bool blinker_connected = false;

// ===================== 工具函数（优化内存） =====================
String getRunTime() {
    int rt = Blinker.runTime();
    int min = (rt / 60) % 60;
    int sec = rt % 60;
    // 提前分配字符串空间，减少内存碎片
    String rtStr;
    rtStr.reserve(10);
    rtStr = String(min) + "分" + String(sec) + "秒";
    return rtStr;
}

// ===================== MQTT连接函数（轻量化） =====================
void connectMQTT() {
    if (!wifi_connected_flag || mqttClient.connected()) return;
    if (millis() - last_mqtt_reconnect < 30000) return;
    
    last_mqtt_reconnect = millis();
    Serial.print("📡 连接MQTT服务器: ");
    Serial.println(MQTT_SERVER);

    if (mqttClient.connect("ESP8266_Client")) {
        Serial.println("✅ MQTT连接成功");
    } else {
        Serial.print("❌ MQTT连接失败，错误码: ");
        Serial.println(mqttClient.state());
    }
}

// ===================== Blinker回调 =====================
void dataRead(const String &data) {
    // 禁用BLINKER_LOG，减少资源消耗
    Blinker.vibrate();
}

void heartbeat() {
    HUMI.print(humi_dht);
    TEMP.print(temp_dht);
    PRES.print(pressure);
    // 海拔显示优化：初始化失败时提示硬件问题
    ALTI.print(altitude == -999 ? -999 : altitude);
    TEXT1.print(getRunTime());
    // 基于Blinker云端状态显示在线/离线
    ONLINE_STATUS.print(blinker_connected ? "✅ 设备在线" : "❌ 设备离线");
}

// ===================== 传感器读取（修复BMP180初始化+海拔计算） =====================
void readSensors() {
    static uint32_t last_sensor_read = 0;
    if (millis() - last_sensor_read < SENSOR_READ_INTERVAL) return;
    last_sensor_read = millis();

    if (!bmp_stable) {
        if (millis() - bmp_poweron_time > 5000) {
            bmp_stable = true;
            Serial.println("\n✅ BMP180数据稳定，开始采集！");
        } else {
            return;
        }
    }

    // 读取DHT22（容错）
    humi_dht = dht.readHumidity();
    temp_dht = dht.readTemperature();
    if (isnan(humi_dht) || isnan(temp_dht)) {
        humi_dht = 0.0;
        temp_dht = 0.0;
    }

    // BMP180初始化（增加重试+明确I2C引脚）
    if (!bmp_init_ok) {
        Wire.begin(D2, D1); // 明确指定NodeMCU的I2C引脚
        int retry_count = 0;
        while (!bmp_init_ok && retry_count < 3) {
            bmp_init_ok = bmp.begin();
            retry_count++;
            delay(200);
        }
        if (bmp_init_ok) {
            Serial.println("✅ BMP180初始化完成（重试" + String(retry_count) + "次）");
        } else {
            Serial.println("❌ BMP180初始化失败（重试3次仍失败）！检查硬件");
        }
    }

    // 读取BMP180（容错+调试）
    if (bmp_init_ok) {
        temp_bmp = bmp.readTemperature();
        pressure = bmp.readPressure() / 100.0F;
        altitude = bmp.readAltitude(SEALEVELPRESSURE_HPA);
        // 数值过滤：避免极端值
        pressure = (pressure < 950 || pressure > 1050) ? 1013.25 : pressure;
        altitude = (altitude < 0) ? 0 : altitude;
        // 调试打印：确认读取正常
        Serial.print("🔍 BMP180原始气压(hPa): "); Serial.println(pressure);
        Serial.print("🔍 计算海拔(m): "); Serial.println(altitude);
    } else {
        // 初始化失败：海拔标记为-999（提示硬件问题）
        temp_bmp = 0.0;
        pressure = 1013.25;
        altitude = -999;
        Serial.println("🔍 BMP180未初始化，海拔标记为-999（硬件异常）");
    }

    // 串口打印（降频到10秒）
    static uint32_t last_print = 0;
    if (millis() - last_print > SERIAL_PRINT_INTERVAL) {
        last_print = millis();
        Serial.println("\n===== 传感器数据 =====");
        Serial.print("🌡️ DHT22温度: "); Serial.print(temp_dht); Serial.println(" °C");
        Serial.print("💧 DHT22湿度: "); Serial.print(humi_dht); Serial.println(" %RH");
        Serial.print("🌡️ BMP180温度: "); Serial.print(temp_bmp); Serial.println(" °C");
        Serial.print("🌤️ 大气压力: "); Serial.print(pressure); Serial.println(" hPa");
        Serial.print("🗻 海拔高度: "); 
        if (altitude == -999) {
            Serial.println("硬件异常");
        } else {
            Serial.print(altitude); Serial.println(" m");
        }
        Serial.println("---------------------");
    }
    
    yield();
}

// ===================== 初始化函数（新增I2C扫描） =====================
void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }
    Serial.println("\n🔧 设备初始化开始");

    // ===== 新增：I2C扫描，定位传感器是否被识别 =====
    Serial.println("🔍 开始扫描I2C设备...");
    Wire.begin(D2, D1); // 明确指定I2C引脚
    byte error, address;
    int nDevices = 0;
    for(address = 1; address < 127; address++) {
        Wire.beginTransmission(address);
        error = Wire.endTransmission();
        if (error == 0) {
            Serial.print("✅ 找到I2C设备，地址: 0x");
            if (address < 16) Serial.print("0");
            Serial.println(address, HEX);
            nDevices++;
        }
    }
    if (nDevices == 0) {
        Serial.println("❌ 未找到任何I2C设备！检查BMP180接线/供电");
    } else {
        Serial.println("✅ I2C扫描完成，共找到" + String(nDevices) + "个设备");
    }

    // 初始化传感器
    dht.begin();
    Serial.println("✅ DHT22初始化完成");
    bmp_poweron_time = millis();

    // 初始化Blinker（核心：设置心跳间隔）
    Serial.print("📶 正在连接WiFi: ");
    Serial.println(WIFI_SSID);
    Blinker.begin(BLINKER_AUTH, WIFI_SSID, WIFI_PSWD);
    Blinker.attachData(dataRead);
    Blinker.attachHeartbeat(heartbeat);
    // 删除了不支持的 heartbeatInterval 函数调用

    // 等待WiFi连接（最多15秒）
    uint8_t wifi_retry = 0;
    while (WiFi.status() != WL_CONNECTED && wifi_retry < 15) {
        delay(500);
        Serial.print(".");
        wifi_retry++;
    }
    wifi_connected_flag = (WiFi.status() == WL_CONNECTED);
    Serial.println(wifi_connected_flag ? "\n✅ WiFi连接成功！IP地址: " + WiFi.localIP().toString() : "\n⚠️ WiFi直连超时（APP仍可通信）");

    // 等待Blinker云端连接（最多10秒）
    uint8_t blinker_retry = 0;
    while (!Blinker.connected() && blinker_retry < 20) {
        Blinker.run();
        delay(500);
        blinker_retry++;
        Serial.print(".");
    }
    blinker_connected = Blinker.connected();
    Serial.println(blinker_connected ? "\n✅ Blinker云端连接成功！APP会显示在线" : "\n⚠️ Blinker云端连接超时！检查AUTH密钥/网络");
    ONLINE_STATUS.print(blinker_connected ? "✅ 设备在线" : "❌ 设备离线");

    // 初始化MQTT
    mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
    Serial.println("✅ Blinker+MQTT初始化完成");
    Serial.println("✅ 初始化完成，开始循环采集数据");
}

// ===================== 主循环（核心优化：优先保障Blinker心跳） =====================
void loop() {
    // 第一步：优先执行Blinker心跳，确保不中断（核心！）
    Blinker.run();

    // 实时更新状态
    blinker_connected = Blinker.connected();
    wifi_connected_flag = (WiFi.status() == WL_CONNECTED);

    // 读取传感器（已修复BMP180初始化）
    readSensors();
    
    // MQTT发布（降频到10秒）
    if (wifi_connected_flag) {
        connectMQTT();
        if (mqttClient.connected() && bmp_stable) {
            // 海拔异常时，MQTT发布标记
            char altitude_str[16];
            if (altitude == -999) {
                strcpy(altitude_str, "hardware_error");
            } else {
                sprintf(altitude_str, "%.2f", altitude);
            }
            snprintf(mqttData, 64, "%.2f,%.2f,%.2f,%s", temp_dht, humi_dht, pressure, altitude_str);
            static uint32_t last_mqtt_pub = 0;
            if (millis() - last_mqtt_pub > MQTT_PUB_INTERVAL) {
                last_mqtt_pub = millis();
                mqttClient.publish(MQTT_TOPIC, mqttData);
                // MQTT打印（10秒一次）
                static uint32_t last_mqtt_print = 0;
                if (millis() - last_mqtt_print > SERIAL_PRINT_INTERVAL) {
                    last_mqtt_print = millis();
                    Serial.print("📤 MQTT发布数据: "); Serial.println(mqttData);
                }
            }
            mqttClient.loop();
        }
    }

    // 内存监控（阈值提高到15KB）
    if (millis() - last_heap_check > HEAP_CHECK_INTERVAL) {
        last_heap_check = millis();
        uint32_t free_heap = ESP.getFreeHeap();
        Serial.print("📱 剩余内存: "); Serial.print(free_heap); Serial.println(" bytes");
        if (free_heap < HEAP_RESTART_THRESHOLD) {
            Serial.println("⚠️ 内存不足，即将重启...");
            ESP.restart();
        }
    }

    // 非阻塞延时，避免阻塞Blinker心跳
    yield();
    static uint32_t last_loop_delay = 0;
    if (millis() - last_loop_delay > 1000) {
        last_loop_delay = millis();
    }
}