#include "definitions.h"
#include <cstdarg>

static H_bridge motor;
static QuadratureEncoder encoder;
static PID controler;
static rgb_sensor *colorSensor=nullptr; // Instancia local de app_main, vida completa del loop.
static ViscosityMode selectedMode=ViscosityMode::NONE;
static rgb_sensor::Color candidateColor=rgb_sensor::UNKNOWN;
static unsigned stableColorReadings=0;
static int64_t lastColorRead=0,pumpingTimeUs=0;
static const char *modeName(){
    return selectedMode==ViscosityMode::HIGH?"HIGH":selectedMode==ViscosityMode::LOW?"LOW":"NONE";
}
static SimplePWM pump;
static Buzzer buzzer;
static StepperMotorNema stepper_1(DIR_1,PUL_1,STEP_DELAY_1);
static StepperMotorNema stepper_2(DIR_2,PUL_2,STEP_DELAY_2);
static uint8_t in[]={FAN_IN_1,FAN_IN_2},ch[]={FAN_CHANNEL_1,FAN_CHANNEL_2};
static uint8_t pins[]={ENCODER_A,ENCODER_B};
static float gains[]={KP,KI,KD};
static Action action=Action::IDLE,lastAction=Action::NONE;
static NextCommand nextCommand=NextCommand::START;
static bool active=false,fan_enabled=false;
static int pasos_1=0,pasos_2=0,phase=0;
static int64_t actionStarted=0,phaseStarted=0,lastPid=0,lastFanLog=0;
static float rpm_filtrada=0;
static uint32_t session=0,lastId=0;
static int64_t lastPeer=0,lastBootNotice=-1000000LL;
static char lastCommand[20]={},cachedVerb[20]={},cachedData[112]={},faultCode[80]={};

struct Input {
    gpio_num_t pin;int64_t debounce;int raw=1,stable=1;int64_t changed=0;
    void begin(int64_t now){raw=stable=gpio_get_level(pin);changed=now;}
    bool update(int64_t now){
        int value=gpio_get_level(pin);
        if(value!=raw){raw=value;changed=now;}
        if(stable!=raw&&now-changed>=debounce){stable=raw;return true;}
        return false;
    }
};
static Input boot{BOOT_PIN,BOOT_DEBOUNCE_US},ir{IR,IR_DEBOUNCE_US};

// Mensajes de aplicacion -> UART -> monitor USB de la VISCO.
static void report(SimpleUART &uart,const char *format,...) {
    if(!session)return;
    char message[112];va_list args;va_start(args,format);
    std::vsnprintf(message,sizeof(message),format,args);va_end(args);
    Protocol::send(uart,session,lastId,"LOG",message);
}
static void stopFan(){fan_enabled=false;motor.setDuty(0);rpm_filtrada=0;}
static void stopLocal(){stopFan();pump.setDuty(0);buzzer.stop();}
static void fail(SimpleUART &uart,const char *reason){
    stopLocal();active=false;
    if(action!=Action::ERROR)std::snprintf(faultCode,sizeof(faultCode),"%s",reason);
    action=Action::ERROR;
    if(session)Protocol::send(uart,session,lastId,"FAULT",faultCode);
}
static void complete(SimpleUART &uart,NextCommand next){
    nextCommand=next;active=false;action=Action::IDLE;
    std::strcpy(cachedVerb,"DONE");
    if(!std::strcmp(lastCommand,"START"))
        std::snprintf(cachedData,sizeof(cachedData),"START,%s",modeName());
    else std::strcpy(cachedData,lastCommand);
    report(uart,"Terminado: %s",lastCommand);
    Protocol::send(uart,session,lastId,cachedVerb,cachedData);
}
static const char *expected(){
    switch(nextCommand){
    case NextCommand::START:return "START";
    case NextCommand::DOWN:return "DOWN";
    case NextCommand::UP:return "UP";
    case NextCommand::DOSE:return "DOSE";
    case NextCommand::BEEP:return "BEEP";
    case NextCommand::CLEAN_MOVE:return "CLEAN_MOVE";
    case NextCommand::WASH:return "WASH";
    case NextCommand::DRY:return "DRY";
    case NextCommand::HOME:return "HOME";
    }
    return "INVALID";
}
static void receive(SimpleUART &uart,const char *line,int64_t now){
    Protocol::Frame f;
    if(!Protocol::parse(line,f))return; // No ejecutar una trama corrupta.
    if(!std::strcmp(f.verb,"STOP")){
        fail(uart,"STOP_MASTER");Protocol::send(uart,f.session,f.id,"STOPPED","SALIDAS_OFF");return;
    }
    if(!std::strcmp(f.verb,"HELLO")&&f.id==0&&f.session){
        if(session&&session!=f.session){
            fail(uart,"MASTER_REINICIADA");Protocol::send(uart,f.session,0,"FAULT","REINICIAR_AMBAS");return;
        }
        bool firstHello=session==0;session=f.session;lastPeer=now;
        Protocol::send(uart,session,0,action==Action::ERROR?"FAULT":"READY",
                       action==Action::ERROR?faultCode:"STEPPERS");
        if(firstHello&&action!=Action::ERROR){
            report(uart,"Lista. Vertical %d pasos; horizontal %d. BOOT local = paro.",NUM_STEPS_1,NUM_STEPS_2);
            report(uart,"IR requerido al iniciar: %s",REQUIRE_IR_TO_START?"SI":"NO");
        }
        return;
    }
    if(!session||f.session!=session)return;
    if(!std::strcmp(f.verb,"HB")&&f.id==0){
        lastPeer=now;Protocol::send(uart,session,0,action==Action::ERROR?"FAULT":"HB_ACK",
                                  action==Action::ERROR?faultCode:"");return;
    }
    if(action==Action::ERROR){Protocol::send(uart,session,f.id,"FAULT",faultCode);return;}
    if(f.id==0)return;
    lastPeer=now;
    if(f.id==lastId){
        if(std::strcmp(f.verb,lastCommand)||*f.data){fail(uart,"ID_REUTILIZADO");return;}
        Protocol::send(uart,session,f.id,cachedVerb,cachedData);return;
    }
    if(f.id<lastId){Protocol::send(uart,session,f.id,"REJECT","ID_ANTIGUO");return;}
    if(active){Protocol::send(uart,session,f.id,"REJECT","SLAVE_OCUPADA");return;}
    if(std::strcmp(f.verb,expected())||*f.data){
        Protocol::send(uart,session,f.id,"REJECT","ORDEN_FUERA_DE_ESTADO");return;
    }
    if(nextCommand==NextCommand::START && REQUIRE_IR_TO_START &&
       (ir.raw!=IR_ACTIVE_LEVEL||ir.stable!=IR_ACTIVE_LEVEL||now-ir.changed<IR_DEBOUNCE_US)){
        Protocol::send(uart,session,f.id,"REJECT","SIN_PRESENCIA_IR");return;
    }
    lastId=f.id;std::strcpy(lastCommand,f.verb);
    std::strcpy(cachedVerb,"ACK");std::strcpy(cachedData,f.verb);
    Protocol::send(uart,session,lastId,cachedVerb,cachedData);
    active=true;actionStarted=now;
    switch(nextCommand){
    case NextCommand::START:
        stopLocal();selectedMode=ViscosityMode::NONE;pumpingTimeUs=0;
        action=Action::SELECT_COLOR;break;
    case NextCommand::DOWN:action=Action::DOWN;break;
    case NextCommand::UP:action=Action::UP;break;
    case NextCommand::DOSE:action=Action::DOSE;break;
    case NextCommand::BEEP:action=Action::BEEP;break;
    case NextCommand::CLEAN_MOVE:action=Action::CLEAN_MOVE;break;
    case NextCommand::WASH:action=Action::WASH;break;
    case NextCommand::DRY:action=Action::DRY;break;
    case NextCommand::HOME:action=Action::HOME;break;
    }
}
static bool step1Done(int target,int64_t now){
    if(now-actionStarted<STEP_DELAY_1)return false;
    if(pasos_1<target&&stepper_1.stepsUpdate())++pasos_1;
    return pasos_1>=target;
}
static bool step2Done(int target,int64_t now){
    if(now-actionStarted<STEP_DELAY_2)return false;
    if(pasos_2<target&&stepper_2.stepsUpdate())++pasos_2;
    return pasos_2>=target;
}

extern "C" void app_main(){
    const esp_err_t w=esp_task_wdt_deinit();
    if(w!=ESP_OK&&w!=ESP_ERR_INVALID_STATE)ESP_ERROR_CHECK(w);
    stepper_1.begin();stepper_2.begin();
    motor.setup(in,ch,FAN_TIMER,FAN_THRESHOLD);motor.setDuty(0);
    pump.setup(PUMP_PIN,PUMP_CHANNEL,0,LEDC_TIMER_8_BIT,PUMP_FREQUENCY_HZ,PUMP_TIMER,LEDC_LOW_SPEED_MODE);
    pump.setDuty(0);buzzer.setup(BUZZER_PIN,BUZZER_CHANNEL,BUZZER_TIMER);
    encoder.setup(pins,DEGREES_PER_EDGE);
    gpio_config_t inputs={};inputs.mode=GPIO_MODE_INPUT;inputs.intr_type=GPIO_INTR_DISABLE;
    inputs.pin_bit_mask=1ULL<<IR;inputs.pull_up_en=GPIO_PULLUP_DISABLE;
    inputs.pull_down_en=GPIO_PULLDOWN_DISABLE;ESP_ERROR_CHECK(gpio_config(&inputs));
    inputs.pin_bit_mask=1ULL<<BOOT_PIN;inputs.pull_up_en=GPIO_PULLUP_ENABLE;ESP_ERROR_CHECK(gpio_config(&inputs));
    boot.begin(esp_timer_get_time());ir.begin(esp_timer_get_time());
    SimpleUART uart(BAUD_RATE,UART_NUM_2,UART_TX,UART_RX,2048);
    ESP_ERROR_CHECK(uart_set_line_inverse(UART_NUM_2,UART_SIGNAL_INV_DISABLE));
    LineReader<Protocol::FRAME_SIZE> receiver;
    SimpleI2C colorBus(COLOR_I2C_HZ,COLOR_I2C_PORT,COLOR_SDA_PIN,COLOR_SCL_PIN);
    rgb_sensor sensor(colorBus);colorSensor=&sensor;
    // No escanear ni leer continuamente: I2C se usa solamente en SELECT_COLOR.

    while(1){
        const int64_t now=esp_timer_get_time();
        ir.update(now);
        bool bootStop=boot.update(now)&&boot.stable==0;
        receiver.poll(uart,[&](const char *line){receive(uart,line,now);});
        if(bootStop)fail(uart,"BOOT_SLAVE");
        if(session&&action!=Action::ERROR&&now-lastPeer>=Protocol::LINK_TIMEOUT_US)fail(uart,"UART_SIN_HEARTBEAT");
        if(!session&&now-lastBootNotice>=1000000LL){Protocol::send(uart,0,0,"BOOT","STEPPERS");lastBootNotice=now;}
        if(active&&action==Action::SELECT_COLOR&&now-actionStarted>=COLOR_TIMEOUT_US)
            fail(uart,"COLOR_NO_DETECTADO");
        else if(active&&now-actionStarted>=ACTION_TIMEOUT_US)fail(uart,"TIMEOUT_ACCION");
        const bool is_new_state=action!=lastAction;lastAction=action;
        if(is_new_state){pasos_1=pasos_2=phase=0;actionStarted=phaseStarted=now;}

        switch(action){
        case Action::IDLE:break;
        case Action::SELECT_COLOR:
            if(is_new_state){
                candidateColor=rgb_sensor::UNKNOWN;stableColorReadings=0;lastColorRead=now;
                report(uart,"Detectando color: SDA23 SCL22. Verde=HIGH/3s, rojo=LOW/6s.");
                if(!colorSensor || !colorSensor->begin()){
                    fail(uart,"COLOR_SENSOR_INIT");break;
                }
                if(!colorSensor->setRanges(COLOR_RED_RANGE,COLOR_GREEN_RANGE,COLOR_MIN_CLEAR)){
                    fail(uart,"COLOR_RANGOS_INVALIDOS");break;
                }
            }
            if(now-lastColorRead>=COLOR_READ_INTERVAL_US){
                lastColorRead=now;
                rgb_sensor::Reading reading;
                if(!colorSensor->read(reading)){
                    candidateColor=rgb_sensor::UNKNOWN;stableColorReadings=0;
                    break; // Aun sin dato valido; el timeout sigue contando.
                }
                const auto color=colorSensor->getColor(reading);
                if(color==rgb_sensor::UNKNOWN){candidateColor=color;stableColorReadings=0;}
                else if(color==candidateColor)++stableColorReadings;
                else {candidateColor=color;stableColorReadings=1;}
                report(uart,"COLOR %s R%.1f G%.1f B%.1f C%u estable=%u/%u",
                    color==rgb_sensor::GREEN?"GREEN":color==rgb_sensor::RED?"RED":"UNKNOWN",
                    reading.red_percent,reading.green_percent,reading.blue_percent,
                    static_cast<unsigned>(reading.clear),stableColorReadings,COLOR_STABLE_READINGS);
                if(stableColorReadings>=COLOR_STABLE_READINGS){
                    selectedMode=color==rgb_sensor::GREEN?ViscosityMode::HIGH:ViscosityMode::LOW;
                    pumpingTimeUs=selectedMode==ViscosityMode::HIGH?PUMP_HIGH_TIME_US:PUMP_LOW_TIME_US;
                    report(uart,"Modo %s guardado para este ciclo. Bomba %.1f s.",modeName(),pumpingTimeUs*1e-6);
                    complete(uart,NextCommand::DOWN);
                }
            }
            break;
        case Action::DOWN:
            if(is_new_state){stepper_1.setDirection(DIR_DOWN);report(uart,"Bajando %d pasos al jabon.",NUM_STEPS_1);}
            if(step1Done(NUM_STEPS_1,now))complete(uart,NextCommand::UP);
            break;
        case Action::UP:
            if(is_new_state){stepper_1.setDirection(DIR_UP);report(uart,"Subiendo %d pasos.",NUM_STEPS_1);}
            if(step1Done(NUM_STEPS_1,now))complete(uart,NextCommand::DOSE);
            break;
        case Action::DOSE:
            if(is_new_state){
                if(selectedMode==ViscosityMode::NONE||pumpingTimeUs<=0){
                    fail(uart,"DOSIS_SIN_COLOR");break;
                }
                stepper_1.setDirection(DIR_DOWN);pump.setDuty(PUMP_DUTY);
                report(uart,"Bomba modo %s: %.0f%% durante %.1f s.",modeName(),PUMP_DUTY,pumpingTimeUs*1e-6);
            }
            if(phase==0&&now-phaseStarted>=pumpingTimeUs){
                pump.setDuty(0);phase=1;report(uart,"Bomba apagada. Bajando %d pasos a muestra.",NUM_STEPS_1);
            }else if(phase==1&&step1Done(NUM_STEPS_1,now))complete(uart,NextCommand::BEEP);
            break;
        case Action::BEEP:
            if(is_new_state){
                report(uart,"Resultado: reproduciendo melodia.");
                if(!buzzer.play(RESULT_MELODY,RESULT_MELODY_SIZE)){fail(uart,"BUZZER_NO_INICIA");break;}
            }
            if(!buzzer.isPlaying())complete(uart,NextCommand::CLEAN_MOVE);
            break;
        case Action::CLEAN_MOVE:
            if(is_new_state){
                stepper_1.setDirection(DIR_UP);stepper_2.setDirection(DIR_TO_CLEANING);
                report(uart,"Limpieza: subiendo la sonda.");
            }
            if(phase==0&&step1Done(NUM_STEPS_1,now)){phase=1;report(uart,"Traslado a limpieza: %d pasos.",NUM_STEPS_2);}
            else if(phase==1&&step2Done(NUM_STEPS_2,now))complete(uart,NextCommand::WASH);
            break;
        case Action::WASH:
            if(is_new_state){stepper_1.setDirection(DIR_DOWN);report(uart,"Bajando %d pasos al agua.",NUM_STEPS_WATER);}
            if(step1Done(NUM_STEPS_WATER,now)){
                // DONE WASH confirma bajada terminada. La MASTER hace el giro
                // y comprueba parada antes de autorizar DRY; aqui no se sube solo.
                report(uart,"Sonda en agua. Esperando lavado y parada del motor en master.");
                complete(uart,NextCommand::DRY);
            }
            break;
        case Action::DRY:
            if(is_new_state){stepper_1.setDirection(DIR_UP);report(uart,"Subiendo a secado: %d pasos.",NUM_STEPS_DRY);}
            if(phase==0&&step1Done(NUM_STEPS_DRY,now)){
                phase=1;phaseStarted=now;lastPid=lastFanLog=now;rpm_filtrada=0;
                controler.setup(gains,PID_DT_US*1e-6f,0.0f,100.0f);fan_enabled=true;
                report(uart,"Ventilador PID: %.0f rpm durante %.1f s.",FAN_TARGET_RPM,DRYING_TIME_US*1e-6);
            }else if(phase==1&&now-phaseStarted>=DRYING_TIME_US){
                stopFan();report(uart,"Ventilador apagado.");complete(uart,NextCommand::HOME);
            }
            break;
        case Action::HOME:
            if(is_new_state){stopLocal();stepper_2.setDirection(DIR_TO_HOME);report(uart,"Regresando %d pasos a origen.",NUM_STEPS_2);}
            if(step2Done(NUM_STEPS_2,now))complete(uart,NextCommand::START);
            break;
        case Action::ERROR:break;
        default:fail(uart,"ACCION_INVALIDA");break;
        }
        // El UNICO PID de ambas PCB esta aqui: ventilador.
        if(fan_enabled&&now-lastPid>=PID_DT_US){
            lastPid=now;float rpm=std::fabs(encoder.getSpeed()/6.0f);
            if(!std::isfinite(rpm)){fail(uart,"ENCODER_VENTILADOR");}
            else{
                rpm_filtrada+=RPM_FILTER_ALPHA*(rpm-rpm_filtrada);
                motor.setDuty(FAN_DIRECTION*controler.calculate(FAN_TARGET_RPM-rpm_filtrada));
                if(now-lastFanLog>=1000000LL){lastFanLog=now;report(uart,"Ventilador: RPM %.1f | referencia %.0f.",rpm_filtrada,FAN_TARGET_RPM);}
            }
        }
        buzzer.update();
    }
}
