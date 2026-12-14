/*===========================================================================
    CalimarMonitor_v2
    SWCG monitor and ThingSpeak/MQTT data uploader

    Monitor 4 discrete fault signals and analog cell current
    Drive external blinker indicating a fault
    Connect to an access point using DHCP
    Send cell current data to ThingSpeak channel 
    Also send data to an MQTT broker

     (c) Didier Juges, 2022-2024

     This version piggy backs behind the display board.
     Schematic: C:\Users\didie\Sync\!House Shared\47 Magnolia\Calimar Pool Chlorinator\Chlorinator Monitor\Calimar Monitor v2.sch

    ThinkSpeak related code from:
    https://docs.arduino.cc/tutorials/generic/WiFi101ThingSpeakDataUploader/

    MQTT code from
    https://randomnerdtutorials.com/esp8266-nodemcu-mqtt-publish-bme680-arduino/

*===========================================================================*/

/*===========================================================================
* D1 Mini Pro pinout:
* A0 = ADC0
* D0 = GPIO16
* D1 = GPIO5 = SCL
* D2 = GPIO4 = SDA
* D3 = GPIO0 (needs to be pulled high at power up)
* D4 = GPIO2 (needs to be pulled high at power up)
* D5 = GPIO14 = SPI_CLK (also LED pin)
* D6 = GPIO12 = MISO
* D7 = GPIO13 = MOSILoad s
* D8 = GPIO15 (needs to be pulled low at power up)
*
* Di mini (and all ESP8266) have no pullup/pulldown on digital inputs.
* At power up GPIO0 and GPIO2 need to be pulled up to Vcc (3.3V) and GPIO15 needs to be pulled to GND, 
* each with a resistor in the range 2K to 10K. 
* see this for reserved pins GPIO0, GPIO2, GPIO15: https://www.instructables.com/ESP8266-Using-GPIO0-GPIO2-as-inputs/
*============================================================================*/

/*===========================================================================
* Versions
*
* 0.0.2   supports Test jumper (to select channel between test and release) and Setup button (to configure channels)
* 0.0.3   Added DS18B20 OneWire temperature sensor on GPIO0
* 0.0.4   Added MQTT broker, 
*         UPLOAD_INTERVAL is 5x faster in Test mode than in Normal mode (1mn default instead of 5mn).
* 0.0.5   fixed average current calculation
* 0.0.6   Check Cell has filter to indicate fault when blinking, like low flow
*         Added Temperature thru DS18B20
* 0.0.7   pressing the SETUP switch forces an immediate data upload
* 0.0.8   Added low salt alarm to mqtt message
* 0.0.9   Better acquisition of flow and check_cell which are blinking indicators and were not always reported in a timely fashion
* 0.1.0   lost salt and high salt also blinking
* 0.1.1   Uses ArduinoOTA for wifi updates
* 0.1.2   Receives MQTT messages
* 0.2.0   moved to PlatformIO
* 0.2.1   Fixed PlatformIO build: moved .ino into src/ root (PlatformIO only converts
*         .ino files it finds directly under src/, not in subfolders), corrected
*         platformio.ini lib_deps to matmunk/DS18B20 (the API the code actually uses,
*         not robtillaart/DS18B20) with explicit OneWire dependency, ignored the
*         ESP32-only AsyncTCP/RPAsyncTCP libraries so ESPAsyncTCP is used on ESP8266,
*         and unflagged -Werror=return-type to work around a bug in matmunk/DS18B20
*         getResolution()
* 0.2.2   Fixed WiFi not reconnecting after a shared power interruption: the initial
*         WiFi.begin() in setup() waited forever with no timeout, so if the router
*         took longer than the ESP8266 to boot back up, the device hung there
*         permanently instead of finishing setup. Now restarts after 30s of no
*         connection so the boot sequence keeps retrying. Also clears stale
*         connection state with WiFi.disconnect() before each reconnect attempt.
* 0.2.3   The swcg/id version message was always published without the "test/" prefix,
*         unlike every other topic, so it didn't follow test mode. Added idTopic, built
*         the same way as the other topics.
* 0.2.4   The alarm function (flow/salt/cell inputs driving RELAY_OUT_PIN) must keep
*         working even if the network is permanently down; networking is secondary.
*         setup() no longer restarts if WiFi doesn't connect within WIFI_CONNECT_TIMEOUT
*         (30s) -- it proceeds into loop() regardless, so alarm monitoring is never
*         gated on having a network. WiFi/MQTT/ThingSpeak keep retrying in the
*         background (event-driven, plus a WIFI_RETRY_INTERVAL backstop in loop()).
*         Also skip the ThingSpeak/MQTT upload outright when WiFi is down instead of
*         attempting it, and bound updateThingSpeak()'s connect() with a short timeout
*         in case WiFi is up locally but the WAN is unreachable.
*===========================================================================*/
const char *Version   = "Calimar Monitor v0.2.4";

#include <ESP8266WiFi.h>
#include <WiFiClient.h>
#include <AsyncMqttClient.h>
#include <AsyncMqttClient.hpp>
#include <Ticker.h>
#include <DS18B20.h>
#include <ESP8266mDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include "secrets.h"   // credentials: copy include/secrets.example.h to include/secrets.h

/* ----- inputs and outputs ----- */
// inputs:
#define CURRENT_PIN     A0  // A0
#define FLOW_PIN        16  // D0 ATTENTION: GPIO16 has no internal pullup!!!
#define LOW_SALT_PIN    14  // D5
#define HIGH_SALT_PIN   12  // D6
#define CHECK_CELL_PIN  13  // D7
#define TEST_PIN        5   // D1 (SCL)
#define SETUP_PIN       0   // D3
#define DS18B20_PIN     4   // D2 (SDA)

// outputs:
#define RELAY_OUT_PIN   2   // D4
#define LED_OUT_PIN     15  // D8

//bool DEBUG_HTTP = true;

/* ----- wifi settings ----- */
const char* ssid     = WIFI_SSID;
const char* password = WIFI_PASSWORD;

#define ARDUINO_OTA_HOSTNAME      "swcg_ota"
// ARDUINO_OTA_PW is defined in secrets.h

//IPAddress local_IP( 192, 168, 0, 9 );
//IPAddress gateway( 192, 168, 0, 1 );
//IPAddress subnet( 255, 255, 255, 0 );
//IPAddress primaryDNS( 192, 168, 0, 1 ); //optional
//IPAddress secondaryDNS( 8, 8, 4, 4 ); //optional

/* ----- ThingSpeak stuff ----- */
char thingSpeakAddress[] = "api.thingspeak.com";
String APIKeyChlorineMonitor = THINGSPEAK_API_KEY; // Write API key for channel 2561629 "Chlorine Generator Monitor"
String ChannelChlorineMonitor = "2561629 SWCG";
String APIKeyTest = THINGSPEAK_TEST_API_KEY;      // channel ID 2615923 "Test2"
String ChannelTest = "2615923 Test2";
String APIKey = "";
String Channel = "";
WiFiClient thingspeak;

// timing stuff
#define UPLOAD_INTERVAL (60000);   // interval to update ThingSpeak (goes 5x faster in Test mode)
#define WIFI_CONNECT_TIMEOUT (30000UL)   // max time to wait for WiFi at boot before proceeding without it
#define WIFI_RETRY_INTERVAL  (30000UL)   // how often to retry WiFi.begin() from loop() while disconnected
#define THINGSPEAK_TIMEOUT   (3000)      // bound the blocking connect() in case WiFi is up but the WAN isn't
unsigned long lastConnectionTime = UPLOAD_INTERVAL;
boolean lastConnected = false;


/* ----- how often to send stuff to Serial ----- */
long lastPrintTime = 0;
const int printInterval = 2000;
int initTimer = 10;

/* ----- IIR filtering constant for average current measurement ----- */
#define FILTER_CONST       400   // IIR filter constant for current

/* ----- temperature sensor ----- */
// DS18B20
DS18B20 ds( DS18B20_PIN );
//uint8_t address[] = {40, 250, 31, 218, 4, 0, 0, 52};
//uint8_t selected;


/* ----- MQTT ----- */
// MQTT_HOST, MQTT_USER and MTT_PASSWORD are defined in secrets.h
//#define MQTT_HOST "broker.hivemq.com"
//#define MQTT_PORT 8883
// For a cloud MQTT broker, type the domain name
//#define MQTT_HOST "example.com"
#define MQTT_PORT 1883

AsyncMqttClient mqttClient;
Ticker mqttReconnectTimer;

// SWCG MQTT Topics
#define MQTT_PUB_ALARM        "swcg/alarm"        // any of No Flow, Check Salt, High Salt or Inspect Cell
#define MQTT_PUB_CURRENT      "swcg/current"      // instantaneous ell current
#define MQTT_PUB_AVG_CURRENT  "swcg/average"      // average cell current
#define MQTT_PUB_TEMPERATURE  "swcg/temperature"  // water temperature
#define MQTT_PUB_NO_FLOW      "swcg/no_flow"
#define MQTT_PUB_HIGH_SALT    "swcg/high_salt"
#define MQTT_PUB_LOW_SALT     "swcg/low_salt"
#define MQTT_PUB_CHECK_CELL   "swcg/check_cell"
#define MQTT_PUB_TEST         "test/"
#define MQTT_PUB_ID           "swcg/id"
#define MQTT_CMD_TOPIC        "swcg/cmd"

#define TOPIC_LENGTH          23  // the longest topic string length + length of MQTT_PUB_TEST

char alarmTopic[TOPIC_LENGTH] = {0};
char currentTopic[TOPIC_LENGTH] = {0};
char avgCurrentTopic[TOPIC_LENGTH] = {0};
char temperatureTopic[TOPIC_LENGTH] = {0};
char noFlowTopic[TOPIC_LENGTH] = {0};
char highSaltTopic[TOPIC_LENGTH] = {0};
char lowSaltTopic[TOPIC_LENGTH] = {0};
char checkCellTopic[TOPIC_LENGTH] = {0};
char cmdTopic[TOPIC_LENGTH] = {0};
char idTopic[TOPIC_LENGTH] = {0};

/* ----- global variables ----- */
WiFiEventHandler wifiConnectHandler;
WiFiEventHandler wifiDisconnectHandler;
Ticker wifiReconnectTimer;
unsigned long previousMillis = 0;
unsigned long lastWifiRetryTime = 0;  // backstop retry from loop(), independent of the WiFi event handlers
const long interval = 10000;
int average;

/* ----- prototypes ----- */
void connectToWifi();
void connectToMqtt();
void onWifiConnect( const WiFiEventStationModeGotIP& event );
void onWifiDisconnect( const WiFiEventStationModeDisconnected& event );
void onMqttConnect( bool sessionPresent );
void onMqttDisconnect( AsyncMqttClientDisconnectReason reason );
void onMqttPublish( uint16_t packetId );

void onMqttMessage( char* topic, char* payload, AsyncMqttClientMessageProperties properties, size_t len, size_t index, size_t total ){
  Serial.println( "Publish received." );
  Serial.print( "  topic: " );
  Serial.println( topic );
  Serial.print( "  qos: " );
  Serial.println( properties.qos );
  Serial.print( "  dup: " );
  Serial.println( properties.dup );
  Serial.print( "  retain: " );
  Serial.println( properties.retain );
  Serial.print( "  len: " );
  Serial.println( len );
  Serial.print( "  index: " );
  Serial.println( index );
  Serial.print( "  total: " );
  Serial.println( total );
}

/*---------------------------------------------------------------------------
* FUNCTION: setup()
*
*---------------------------------------------------------------------------*/
void setup(){
  int setup_input;

  Serial.begin( 115200 );

  pinMode( RELAY_OUT_PIN, OUTPUT );
  pinMode( LED_OUT_PIN, OUTPUT );

  pinMode( FLOW_PIN, INPUT_PULLUP );
  pinMode( LOW_SALT_PIN, INPUT_PULLUP );
  pinMode( HIGH_SALT_PIN, INPUT_PULLUP );
  pinMode( CHECK_CELL_PIN, INPUT_PULLUP );
  pinMode( SETUP_PIN, INPUT_PULLUP );
  pinMode( TEST_PIN, INPUT_PULLUP );

  Serial.print( "\n\n\nChlorine Cell Monitor " );
  Serial.println( Version );

  digitalWrite( RELAY_OUT_PIN, 0 ); // BLINK THE ALARM FOR A FEW SECONDS

  //if( !WiFi.config( local_IP, gateway, subnet, primaryDNS, secondaryDNS )){
  //  Serial.println( "STA Failed to configure" );
  //}
  //delay( 500 );

  setup_input = digitalRead( SETUP_PIN );
  if( setup_input == 0 ){
    digitalWrite( LED_OUT_PIN, 1 );
    // start SoftAP for configuration
    // ...
  }else{
    digitalWrite( LED_OUT_PIN, 0 );
  }

  // Register WiFi event handlers before attempting to connect, so that any connection
  // failure during the initial attempt below (not just later drops) is caught by
  // onWifiDisconnect() and retried in the background via wifiReconnectTimer.
  wifiConnectHandler = WiFi.onStationModeGotIP( onWifiConnect );
  wifiDisconnectHandler = WiFi.onStationModeDisconnected( onWifiDisconnect );

  Serial.print( "Connecting to " );
  Serial.println( ssid );

  WiFi.begin( ssid, password );

  {
    unsigned long wifiConnectStart = millis();
    while( WiFi.status() != WL_CONNECTED && millis() - wifiConnectStart < WIFI_CONNECT_TIMEOUT ){
      delay( 100 );
      Serial.print( "." );
    }
  }
  lastWifiRetryTime = millis();

  // The alarm-monitoring function (flow/salt/cell inputs driving RELAY_OUT_PIN in loop())
  // must keep working even if the network is permanently down, so we only wait up to
  // WIFI_CONNECT_TIMEOUT here and then proceed regardless. If still not connected, WiFi
  // keeps retrying in the background (onWifiDisconnect()/wifiReconnectTimer, backstopped
  // by the retry check in loop()); MQTT and ThingSpeak simply stay idle until it succeeds.
  if( WiFi.status() == WL_CONNECTED ){
    Serial.println( "" );
    Serial.println( "WiFi connected!" );
    Serial.print( "IP address: " );
    Serial.println( WiFi.localIP() );
    Serial.print( "ESP Mac Address: " );
    Serial.println( WiFi.macAddress() );
    Serial.print( "Subnet Mask: " );
    Serial.println( WiFi.subnetMask() );
    Serial.print( "Gateway IP: " );
    Serial.println( WiFi.gatewayIP() );
    Serial.print( "DNS: " );
    Serial.println( WiFi.dnsIP() );
  }else{
    Serial.println( "" );
    Serial.println( "WiFi not connected after timeout -- continuing without network. Alarm monitoring stays active; WiFi/MQTT/ThingSpeak will keep retrying in the background." );
  }

  if( digitalRead( TEST_PIN ) == 0 ){
    // test mode
    APIKey = String( APIKeyTest );
    Channel = String( ChannelTest );
    average = FILTER_CONST/10;
    strcpy( alarmTopic, MQTT_PUB_TEST );
    strcpy( currentTopic, MQTT_PUB_TEST );
    strcpy( avgCurrentTopic, MQTT_PUB_TEST );
    strcpy( temperatureTopic, MQTT_PUB_TEST );
    strcpy( noFlowTopic, MQTT_PUB_TEST );
    strcpy( highSaltTopic, MQTT_PUB_TEST );
    strcpy( lowSaltTopic, MQTT_PUB_TEST );
    strcpy( checkCellTopic, MQTT_PUB_TEST );
    strcpy( cmdTopic, MQTT_PUB_TEST );
    strcpy( idTopic, MQTT_PUB_TEST );
  }else{
    // normal mode
    APIKey = String( APIKeyChlorineMonitor );
    Channel = String( ChannelChlorineMonitor );
    average = FILTER_CONST;
  }
  strcat( alarmTopic, MQTT_PUB_ALARM );
  strcat( currentTopic, MQTT_PUB_CURRENT );
  strcat( avgCurrentTopic, MQTT_PUB_AVG_CURRENT );
  strcat( temperatureTopic, MQTT_PUB_TEMPERATURE );
  strcat( noFlowTopic, MQTT_PUB_NO_FLOW );
  strcat( highSaltTopic, MQTT_PUB_HIGH_SALT );
  strcat( lowSaltTopic, MQTT_PUB_LOW_SALT );
  strcat( checkCellTopic, MQTT_PUB_CHECK_CELL );
  strcat( cmdTopic, MQTT_CMD_TOPIC );
  strcat( idTopic, MQTT_PUB_ID );

  Serial.println( "ThingSpeak Channel: " + Channel );

  delay( 3000 );
  digitalWrite( RELAY_OUT_PIN, 1 );
  digitalWrite( LED_OUT_PIN, 0 );

  delay( 1000 );
  Serial.printf( "OneWire Devices: %d\n", ds.getNumberOfDevices() );
  while( ds.selectNext()){
    uint8_t address[8];
    ds.getAddress( address );
    Serial.print( "DS18B20 Address: " );
    for( uint i = 0; i<8; i++ ){
      Serial.print( address[i] );
      Serial.print( " " );
    }
    Serial.println( " " );
  }

  // MQTT setup (WiFi event handlers were already registered above, before connecting)
  mqttClient.onConnect( onMqttConnect );
  mqttClient.onDisconnect( onMqttDisconnect );
  mqttClient.onPublish( onMqttPublish );
  mqttClient.setServer( MQTT_HOST, MQTT_PORT );
  mqttClient.onMessage( onMqttMessage );
  //mqttClient.onSubscribe( onMqttSubscribe );
  //mqttClient.onUnsubscribe( onMqttUnsubscribe );
  // If your broker requires authentication (username and password), set them below
  mqttClient.setCredentials( MQTT_USER, MTT_PASSWORD );
  if( WiFi.status() == WL_CONNECTED ){
    mqttClient.connect();
  }
  // if WiFi isn't up yet, onWifiConnect() will call connectToMqtt() once it is

  // setup over the air updates
  ArduinoOTA.setHostname( ARDUINO_OTA_HOSTNAME );
  ArduinoOTA.setPassword( ARDUINO_OTA_PW );
  // OTA callbacks
  ArduinoOTA.onStart([]() {
    String type;
    if( ArduinoOTA.getCommand() == U_FLASH ){
      type = "sketch";
    }else{  // U_FS
      type = "filesystem";
    }
    // NOTE: if updating FS this would be the place to unmount FS using FS.end()
    Serial.println("Start updating " + type);
  });

  ArduinoOTA.onEnd([]() {
    Serial.println( "\nEnd" );
  });

  ArduinoOTA.onProgress([]( unsigned int progress, unsigned int total ){
    Serial.printf( "Progress: %u%%\r", (progress / (total / 100)) );
  });

  ArduinoOTA.onError([]( ota_error_t error ){
    Serial.printf( "Error[%u]: ", error );
    if( error == OTA_AUTH_ERROR ){
      Serial.println( "Auth Failed" );
    }else if( error == OTA_BEGIN_ERROR ){
      Serial.println( "Begin Failed" );
    }else if( error == OTA_CONNECT_ERROR ){
      Serial.println( "Connect Failed" );
    }else if( error == OTA_RECEIVE_ERROR ){
      Serial.println( "Receive Failed" );
    }else if( error == OTA_END_ERROR ){
      Serial.println( "End Failed" );
    }
  });

  Serial.printf( "Starting ArduinoOTA under %s\n", ARDUINO_OTA_HOSTNAME );
  ArduinoOTA.begin();
} // setup()


/*---------------------------------------------------------------------------
* FUNCTION: loop()
*
*---------------------------------------------------------------------------*/
void loop(){
  //WiFiClient client = server.available();   // listen for incoming clients
  float current, temp;
  static float avg_current=0;
  static bool no_flow=false, check_cell=false;
  static bool low_salt=false, high_salt=false;
  unsigned long ms, sec, mn, hr, d;
  int test_input;
  bool alarm;

  ArduinoOTA.handle();

  test_input = digitalRead( TEST_PIN ); // test pin is used to select the ThingSpeak channel.
                                        // If TEST_PIN jumper is installed, go to Test2 channel
                                        // If not, go to Chlorine Generator cannel
                                        // also UPLOAD_INTERVAL is 5 x shorter in test mode
  
  // check cell blinks fast
  if( digitalRead( CHECK_CELL_PIN ) == 0 )
    check_cell = true;  // to make sure we catch it. This fault typcally blinks very briefly
  // flow pin blinks relatively slowly after pump just started
  if( digitalRead( FLOW_PIN ) == 0 )
    no_flow = true;
  if( digitalRead( LOW_SALT_PIN ) == 0 )
    low_salt = true;
  if( digitalRead( HIGH_SALT_PIN ) == 0 )
    high_salt = true;
  if( no_flow || low_salt || high_salt ){
    digitalWrite( RELAY_OUT_PIN, 0 );
    alarm = true;
  }else{
    digitalWrite( RELAY_OUT_PIN, 1 );
    alarm = false;
  }

  // Alarm monitoring above is done unconditionally every loop() regardless of network
  // status. This is just a non-blocking backstop retry in case WiFi is still down --
  // WiFi.begin() only kicks off an attempt asynchronously, it doesn't wait for it.
  if( WiFi.status() != WL_CONNECTED && millis() - lastWifiRetryTime > WIFI_RETRY_INTERVAL ){
    lastWifiRetryTime = millis();
    connectToWifi();
  }

  // print current to Serial Monitor
  if( millis() - lastPrintTime > printInterval || digitalRead( SETUP_PIN ) == 0 ){
    //if( digitalRead( TEST_PIN ) == 0 )
      // TEST mode, read temp every 2 seconds
      temp = ds.getTempC();

    current = analogRead( CURRENT_PIN );
    current = current*6.5/80;    // rough scaling, nominal current is 6.5A with ADC = 80

    // count is used to make it easier to see when Serial.print is updated even though the data may not change
    // (useful when testing)
    Serial.printf( "Current: %4.2f", current );
    Serial.printf( ", Temperature: %4.1f", temp );
    if( alarm ){
      Serial.printf( ", Flow: %d", no_flow );
      Serial.printf( ", Low Salt: %d", low_salt );
      Serial.printf( ", High salt: %d", high_salt );
      Serial.printf( ", Check cell: %d", check_cell );
      Serial.print( ", Alarm ON" );
    }else
      Serial.print( ", Alarm OFF" );
   
    lastPrintTime = millis();

    // Update ThingSpeak
    d = UPLOAD_INTERVAL;
    if( digitalRead( TEST_PIN ) == 0 || initTimer > 0 ){
      d /= 5;
    }
    if( initTimer > 0 )
      initTimer--;

    ms = d - (millis() - lastConnectionTime);
    sec = ms/1000;
    mn = sec/60;
    hr = mn/60;
    sec %= 60;
    mn %= 60;
    hr %= 24;
    Serial.printf( ", Next upload in: %2d:%02d:%02d\n", hr, mn, sec );

    // if pressing the SETUP switch, sends data immediately
    if( digitalRead( TEST_PIN ) == 0 && digitalRead( SETUP_PIN ) == 0 ){
      Serial.println( "Setup pressed" );
      delay( 50 );  // debounce
      if( digitalRead( TEST_PIN ) == 0 && digitalRead( SETUP_PIN ) == 0 ){
        Serial.println( "Setup pressed long enough" );
        d = 0;
        while( digitalRead( SETUP_PIN ) == 0 ){}
      }
    }
    if( (millis() - lastConnectionTime > d )){  // !thingspeak.connected() &&
      // speed up the averaging after loss of power (long term average is arond 2.5
      // avg_current is intended to make it clearer if the system has not been producing for a little while
      if( current > 2.5 && avg_current < 2.5 )
        avg_current = 2.5;
      // digital filtering/averaging
      avg_current = (avg_current * (average-1) + current) / average;
      Serial.printf( "Avg Current: %4.2f\n", avg_current );

      // Reporting only -- skip it outright when WiFi is down instead of blocking loop()
      // on a doomed connect() attempt. The alarm relay above is already driven straight
      // from the live digitalRead()s every iteration, independent of all of this.
      if( WiFi.status() == WL_CONNECTED ){
        Serial.printf( "Uploading to ThingSpeak channel %s...\n", Channel.c_str() );
        updateThingSpeak( "field1=" + String( current ) + "&field2=" + String( no_flow ) + "&field3=" + String( low_salt ) +
          "&field4=" + String( high_salt ) + "&field5=" + String( check_cell ) + "&field6=" + String( temp ) +
          "&field7=" + String( avg_current ) );

        //Serial.println( "Uploading to MQTT..." );
        Publish( alarmTopic, alarm);
        delay( 100 );
        Publish( currentTopic, current );
        delay( 100 );
        Publish( avgCurrentTopic, avg_current );
        delay( 100 );
        Publish( temperatureTopic, temp );
        delay( 100 );
        Publish( noFlowTopic, no_flow );
        delay( 100 );
        Publish( highSaltTopic, high_salt );
        delay( 100 );
        Publish( lowSaltTopic, low_salt );
        delay( 100 );
        Publish( checkCellTopic, check_cell );
        delay( 100 );
        mqttClient.publish( idTopic, 0, false, (const char *)Version );
      }else{
        Serial.println( "WiFi not connected, skipping ThingSpeak/MQTT upload." );
      }

      check_cell = false;
      no_flow = false;
      low_salt = false;
      high_salt = false;

      lastConnectionTime = millis();
    }
  } 
} // loop()

void Publish( const char* topic, float value ){
    //const char* topic, uint8_t qos, bool retain, const char* payload = nullptr, size_t length = 0, bool dup = false, uint16_t message_id = 0
      uint16_t id = mqttClient.publish( topic, 0, false, String( value ).c_str() );
      Serial.printf( "Publishing on topic %s %4.2f at QoS 1, packetId: %i ", topic, value, id );
      Serial.printf( "Value: %.2f \n", value );
} // Publish() 

void updateThingSpeak( String tsData ){
  // bounds the blocking connect() call in case WiFi is connected locally but the
  // WAN/DNS is unreachable, so a permanently-down internet link can't stall loop()
  thingspeak.setTimeout( THINGSPEAK_TIMEOUT );
  if( thingspeak.connect( thingSpeakAddress, 80 )){
    thingspeak.print( "POST /update HTTP/1.1\n" );
    thingspeak.print( "Host: api.thingspeak.com\n" );
    thingspeak.print( "Connection: close\n" );
    thingspeak.print( "X-THINGSPEAKAPIKEY: " + APIKey + "\n" );
    thingspeak.print( "Content-Type: application/x-www-form-urlencoded\n" );
    thingspeak.print( "Content-Length: " );
    thingspeak.print( tsData.length() );
    thingspeak.print( "\n\n" );
    thingspeak.print( tsData );
    //lastConnected = thingspeak.connected();
    delay( 1000 );
    // Disconnect from ThingSpeak
    //if( !thingspeak.connected() && lastConnected ){
      thingspeak.stop();
    //}
  }
} // updateThingSpeak()

void connectToWifi() {
  Serial.println("Connecting to Wi-Fi...");
  // clear any stale connection state before retrying -- helps recovery if the AP came
  // back up with a different channel/BSSID after its own power interruption
  WiFi.disconnect();
  WiFi.begin( ssid, password );
} // ConnectToWifi()

void connectToMqtt(){
  //Serial.println( "Connecting to MQTT..." );
  mqttClient.connect();
} //connectToMqtt()

void onWifiConnect( const WiFiEventStationModeGotIP& event ){
  Serial.println( "Connected to Wi-Fi." );
  connectToMqtt();
} // onWifiConnect()

void onWifiDisconnect( const WiFiEventStationModeDisconnected& event ){
  Serial.println( "Disconnected from Wi-Fi." );
  mqttReconnectTimer.detach(); // ensure we don't reconnect to MQTT while reconnecting to Wi-Fi
  wifiReconnectTimer.once( 2, connectToWifi );
} // onWifiDisconnect()

void onMqttConnect( bool sessionPresent ){
  Serial.println( "Connected to MQTT." );
  Serial.print( "Session present: " );
  Serial.println( sessionPresent );
} //onMqttConnect()

void onMqttDisconnect( AsyncMqttClientDisconnectReason reason ){
  //Serial.println( "Disconnected from MQTT." );
  if( WiFi.isConnected() ){
    mqttReconnectTimer.once( 2, connectToMqtt );
  }
} // onMqttDisconnect()

void onMqttPublish( uint16_t packetId ){
  Serial.print( "Publish acknowledged, packetId: " );
  Serial.println( packetId );
} // onMqttPublish()

