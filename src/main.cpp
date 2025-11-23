#include <Arduino.h>
#include <ArduinoHA.h>
#include <FastAccelStepper.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>

Preferences preferences;

const char *ssid = "SSIDSSID";
const char *password = "passwordpassword";
uint32_t last_ota_time = 0;

#define dirPinStepper     3
#define enablePinStepper  10
#define stepPinStepper    4

const int32_t blinds_1r_steps   = 210960;
int32_t blinds_top_pos      = 0;
int32_t blinds_buttom_pos   = 0;
int32_t blinds_now_pos      = 0;

FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepper = NULL;

#define Hall_B            1

#define MQTT_SERVER       "192.168.1.1"

WiFiClient wifiClient;   // MQTT Controller

HADevice haDevice;
HAMqtt mqtt(wifiClient, haDevice, 10); // Num devices

HACover haCover("Blinds", HACover::Features::PositionFeature);
HASensorNumber blinds_now_pos_sensor("Blinds_Position_Now");
HAButton homing_button("Homing_Button");
HAButton stop_button("Stop");
HAButton manual_1r_forward_button("Manual_1R_Forward");
HAButton manual_1r_backward_button("Manual_1R_Backward");
HAButton set_top_button("Set_Top_Position");
HAButton set_buttom_button("Set_Buttom_Position");
HAButton manual_home_button("Manual_Home");
HANumber blinds_percent("Blinds_Percent", HANumber::PrecisionP0);

enum CoverState {
  COVER_STOPPED,
  COVER_CLOSED,
  COVER_OPENING,
  COVER_CLOSING,
  COVER_OPEN
};

CoverState cover_state_next = COVER_STOPPED;
CoverState cover_state_current = COVER_STOPPED;

bool hall_triggered = false;
bool just_homed = false;

bool mqtt_initialized = false; 

void onCoverCommand(HACover::CoverCommand cmd, HACover* sender) {
    if (cmd == HACover::CommandOpen) {
        cover_state_next = COVER_OPENING;
    } else if (cmd == HACover::CommandClose) {
        cover_state_next = COVER_CLOSING;
    } else if (cmd == HACover::CommandStop) {
        cover_state_next = COVER_STOPPED;
    }
}

void onButtonCommand(HAButton* sender)
{
    if (sender == &homing_button) {
      stepper->moveTo(blinds_1r_steps * -30);
    } else if (sender == &stop_button) {
      stepper->stopMove();
    } else if (sender == &set_top_button) {
      blinds_top_pos = blinds_now_pos;
      preferences.putLong("bld_top_pos", blinds_top_pos);
    } else if (sender == &set_buttom_button) {
      blinds_buttom_pos = blinds_now_pos;
      preferences.putLong("bld_btm_pos", blinds_buttom_pos);
    } else if (sender == &manual_1r_forward_button) {
      stepper->moveTo(stepper->getCurrentPosition() + blinds_1r_steps);
    } else if (sender == &manual_1r_backward_button) {
      stepper->moveTo(stepper->getCurrentPosition() - blinds_1r_steps);
    } else if (sender == &manual_home_button) {
      stepper->stopMove();
      just_homed = true;
    } 
}

void onNumberCommand(HANumeric number, HANumber* sender)
{
    if (!number.isSet()) {
        // the reset command was send by Home Assistant
    } else {
      uint8_t percent_target = number.toUInt8();
      int32_t targetpos = map(percent_target,0,100,blinds_top_pos,blinds_buttom_pos);
      stepper->moveTo(targetpos);
    }

    sender->setState(number);
}

void configureMQTT()
{
  byte mac[6];
  WiFi.macAddress(mac);

  haDevice.setUniqueId(mac, sizeof(mac));

  haDevice.setName("Blinds-Control");
  haDevice.setModel("Blinds-Control V1.0");
  haDevice.setManufacturer("D9Lab");
  haDevice.setSoftwareVersion("1.1.0");

  haCover.setName("Blinds");
  haCover.onCommand(onCoverCommand);

  blinds_now_pos_sensor.setName("Binds Position Now");
  blinds_now_pos_sensor.setUnitOfMeasurement("steps");

  homing_button.setName("Homing Button");
  homing_button.onCommand(onButtonCommand);
  stop_button.setName("Stop");
  stop_button.onCommand(onButtonCommand);
  manual_1r_forward_button.setName("Manual 1R Forward");
  manual_1r_forward_button.onCommand(onButtonCommand);
  manual_1r_backward_button.setName("Manual 1R Backward");
  manual_1r_backward_button.onCommand(onButtonCommand);
  set_top_button.setName("Set Top Position");
  set_top_button.onCommand(onButtonCommand);
  set_buttom_button.setName("Set Buttom Position");
  set_buttom_button.onCommand(onButtonCommand);
  manual_home_button.setName("Manual Home");
  manual_home_button.onCommand(onButtonCommand);

  blinds_percent.onCommand(onNumberCommand);
  blinds_percent.setIcon("mdi:percent");
  blinds_percent.setName("Blinds Percentage");
  blinds_percent.setMin(10);
  blinds_percent.setMax(95);
  blinds_percent.setStep(1.0f);
  blinds_percent.setRetain(true);

  mqtt.begin(MQTT_SERVER, 1883U);

  Serial.printf("Begin MQTT on server \"%s\"\n", MQTT_SERVER);
}

void loopMQTT() {
  if (!mqtt_initialized)
  {
    if (WiFi.isConnected())
    {
      mqtt_initialized = true;
      configureMQTT();
    }
  }
  else {
    mqtt.loop();
  }
}

void loopHome(){
  if (just_homed == true) {
    if (stepper->isRunning() == false) {
      stepper->setCurrentPosition(0);
      just_homed = false;
    }
  }
}

int pos = 0;
int old_pos = 0;

void loopCoverPositionReport() {
  pos = map(blinds_now_pos,blinds_top_pos,blinds_buttom_pos,0,100);
  if (pos < 0 || pos >100) {
    pos = 0;
  }
  if (pos != old_pos) {
    haCover.setPosition(pos);
    old_pos = pos;
  }
}

void loopMotor() {
  if (hall_triggered) {
    Serial.println("Hall triggered");
    hall_triggered = false;
    just_homed = true;
    switch (cover_state_current) {
      case COVER_OPENING:
        cover_state_next = CoverState::COVER_OPEN;
        break;
      case COVER_CLOSING:
        cover_state_next = CoverState::COVER_CLOSED;
        break;
      default:
        cover_state_next = CoverState::COVER_STOPPED;
        break;
    }
  }

  if (cover_state_next != cover_state_current) { // State change

  cover_state_current = cover_state_next;

    switch (cover_state_current) {
      case COVER_OPENING:
        if (mqtt_initialized) 
        {
          haCover.setState(HACover::CoverState::StateOpening);
        }
        stepper->moveTo(preferences.getLong("bld_top_pos", 210960));
        Serial.println("Cover state: Opening");
        break;
      case COVER_CLOSING:
        if (mqtt_initialized)
        {
          haCover.setState(HACover::CoverState::StateClosing);
        }
        stepper->moveTo(preferences.getLong("bld_btm_pos", 421920));
        Serial.println("Cover state: Closing");
        break;
      case COVER_OPEN:
        if (mqtt_initialized)
        {
          haCover.setState(HACover::CoverState::StateOpen);
        }
        stepper->stopMove();
        Serial.println("Cover state: Open"); 
        break;
      case COVER_CLOSED:
        if (mqtt_initialized)
        {
          haCover.setState(HACover::CoverState::StateClosed);
        }
        stepper->stopMove();
        Serial.println("Cover state: Closed"); 
        break;
      case COVER_STOPPED:
      default:
        if (mqtt_initialized)
        {
          haCover.setState(HACover::CoverState::StateStopped);
        }
        Serial.println("Cover state: Stopped"); 
        break;
    };
  }

}

unsigned long button_time = 0;
unsigned long last_button_time = 0;

void IRAM_ATTR hall_Homing_Callback() {
  button_time = millis();
  if (button_time - last_button_time > 250) {
    hall_triggered = true;
    stepper->stopMove();
    last_button_time = button_time;
  }
}

void setup() {
  Serial.begin(115200);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  while (WiFi.waitForConnectResult() != WL_CONNECTED) {
    Serial.println("Connecting...");
    delay(1000);
  }
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  pinMode(Hall_B, INPUT);

  ArduinoOTA.setPort(3232);
  ArduinoOTA.setHostname("blinds-control");
  ArduinoOTA.setPassword("87hf789h942f8932j832qfdq2q");
  ArduinoOTA
    .onStart([]() {
      String type;
      if (ArduinoOTA.getCommand() == U_FLASH) {
        type = "sketch";
      } else {  // U_SPIFFS
        type = "filesystem";
      }

      // NOTE: if updating SPIFFS this would be the place to unmount SPIFFS using SPIFFS.end()
      Serial.println("Start updating " + type);
    })
    .onEnd([]() {
      Serial.println("\nEnd");
    })
    .onProgress([](unsigned int progress, unsigned int total) {
      if (millis() - last_ota_time > 500) {
        Serial.printf("Progress: %u%%\n", (progress / (total / 100)));
        last_ota_time = millis();
      }
    })
    .onError([](ota_error_t error) {
      Serial.printf("Error[%u]: ", error);
      if (error == OTA_AUTH_ERROR) {
        Serial.println("Auth Failed");
      } else if (error == OTA_BEGIN_ERROR) {
        Serial.println("Begin Failed");
      } else if (error == OTA_CONNECT_ERROR) {
        Serial.println("Connect Failed");
      } else if (error == OTA_RECEIVE_ERROR) {
        Serial.println("Receive Failed");
      } else if (error == OTA_END_ERROR) {
        Serial.println("End Failed");
      }
    });

  ArduinoOTA.begin();

  engine.init();
  stepper = engine.stepperConnectToPin(stepPinStepper);
  if (stepper) {
    Serial.println("STEPPER OK");
    stepper->setDirectionPin(dirPinStepper, false);
    stepper->setEnablePin(enablePinStepper);
    stepper->setAutoEnable(true);

    stepper->setDelayToEnable(50);
    stepper->setDelayToDisable(1000);

    stepper->setSpeedInHz(10548);
    stepper->setAcceleration(6500);
  } else {
    while (true) {
      Serial.println("STEPPER init Error");
      delay(1000);
    }
  }

  attachInterrupt(digitalPinToInterrupt(Hall_B), hall_Homing_Callback, RISING);

  preferences.begin("bld_poses", false);
  blinds_top_pos = preferences.getLong("bld_top_pos", 210960);
  blinds_buttom_pos = preferences.getLong("bld_btm_pos", 421920);
  blinds_now_pos = preferences.getLong("bld_now_pos", 0);
  if (blinds_now_pos != 0) {
    stepper->setCurrentPosition(blinds_now_pos);
  }

}

int32_t blinds_now_pos_old = -100;
unsigned long lastUpdateAt = 0;
unsigned long lastSaveAt = 0;

void loop() {

  ArduinoOTA.handle();
  loopMQTT();
  loopMotor();
  loopHome();
  if ((millis() - lastUpdateAt) > 1000) {
    blinds_now_pos = stepper->getCurrentPosition();
    if (blinds_now_pos != blinds_now_pos_old) {
      blinds_now_pos_sensor.setValue(blinds_now_pos);
      blinds_now_pos_old = blinds_now_pos;
    }
    loopCoverPositionReport();
    lastUpdateAt = millis();
    }
  if ((millis() - lastSaveAt) > 30000) {
    if ((preferences.getLong("bld_now_pos", 0) != blinds_now_pos) && (stepper->isRunning() == false)) {
      preferences.putLong("bld_now_pos", blinds_now_pos);
    }
    lastSaveAt = millis();
  }
}