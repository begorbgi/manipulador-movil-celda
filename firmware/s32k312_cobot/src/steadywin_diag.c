#include "steadywin_diag.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

#define SW_STEPS 6u
static const uint8_t cmds[SW_STEPS] = {0xB1,0xB2,0xB4,0xB4,0xB4,0xB4};
static const uint8_t ids[SW_STEPS]  = {0,0,0x00,0x01,0x02,0x14};
static const char *labels[SW_STEPS] = {"VERSION","FAULT","BUS_VOLTAGE","DRIVER_TEMP","MOTOR_TEMP","OUTPUT_RPM"};
static sw_diag_config_t c;
static uint32_t start_ms, next_ms;
static uint8_t step, retries;
static bool awaiting, initialized;

static void report(const char *fmt, ...) {
    char s[224]; va_list ap; va_start(ap,fmt);
    vsnprintf(s,sizeof(s),fmt,ap); va_end(ap);
    if(c.log) c.log(s);
}
static const char *result_desc(uint8_t x) {
    switch(x) {
        case 0x00:return "OK";
        case 0x01:return "Fallo generico";
        case 0x02:return "Comando desconocido";
        case 0x03:return "ID desconocido";
        case 0x04:return "Registro solo lectura";
        case 0x05:return "Registro desconocido";
        case 0x06:return "Formato de cadena invalido";
        case 0x07:return "Formato de datos invalido";
        case 0x0B:return "Registro solo escritura";
        default:return "Codigo de resultado no documentado";
    }
}
static void fault_desc(uint8_t x) {
    if(!x){ report("[OK] Motor sin fallos reportados (FaultNo=0x00)\r\n"); return; }
    report("[ERROR MOTOR] FaultNo=0x%02X\r\n",x);
    if(x & 0x01)report("  - Frecuencia FOC demasiado alta\r\n");
    if(x & 0x02)report("  - Sobrevoltaje\r\n");
    if(x & 0x04)report("  - Bajo voltaje\r\n");
    if(x & 0x08)report("  - Sobretemperatura\r\n");
    if(x & 0x10)report("  - Fallo de arranque\r\n");
    if(x & 0x40)report("  - Sobrecorriente\r\n");
    if(x & 0x80)report("  - Excepcion de software\r\n");
    if(x & 0x20)report("  - Bit 0x20 no descrito en tabla de fallos\r\n");
}
static void advance(uint32_t now_ms) {
    awaiting=false; retries=0; step=(uint8_t)((step+1u)%SW_STEPS);
    next_ms=now_ms+c.interval_ms;
}
void sw_diag_init(const sw_diag_config_t *cfg,uint32_t now_ms){
    memset(&c,0,sizeof(c));initialized=false;
    if(!cfg||!cfg->send||!cfg->log)return;
    c=*cfg;
    if(!c.timeout_ms)c.timeout_ms=500;
    if(!c.interval_ms)c.interval_ms=250;
    initialized=true; step=0; retries=0; awaiting=false;next_ms=now_ms;
    report("[INFO] SteadyWin nativo rev2.2, diagnostico SOLO LECTURA\r\n");
    report("[INFO] CAN TX=0x%03X RX=0x%03X; sin start/stop/movimiento/ack faults\r\n",c.tx_id,c.rx_id);
    report("[INFO] Este protocolo no requiere Heartbeat ODrive/CANSimple\r\n");
}
void sw_diag_tick(uint32_t now_ms){
    uint8_t data[8]={0};
    if(!initialized)return;
    if(awaiting){
        if((uint32_t)(now_ms-start_ms)<c.timeout_ms)return;
        report("[ERROR RX TIMEOUT] %s: sin respuesta de ID CAN 0x%03X (%lu ms). Revisar IDs, protocolo, baudrate, cableado, terminacion y alimentacion.\r\n",
               labels[step],c.rx_id,(unsigned long)c.timeout_ms);
        awaiting=false;
        if(++retries<2){next_ms=now_ms+100;return;}
        advance(now_ms);return;
    }
    if((int32_t)(now_ms-next_ms)<0)return;
    data[0]=cmds[step];data[1]=ids[step];
    report("[TX] %s cmd=0x%02X indicador=0x%02X id=0x%03X DLC=8\r\n",labels[step],data[0],data[1],c.tx_id);
    if(!c.send(c.tx_id,data)){
        report("[ERROR TX] Driver CAN rechazo/ocupo envio de %s. Comprobar estado TX MB, bus-off y configuracion.\r\n",labels[step]);
        advance(now_ms);return;
    }
    awaiting=true; start_ms=now_ms;
}
void sw_diag_receive(uint16_t can_id,const uint8_t data[8],uint8_t dlc,uint32_t now_ms){
    uint32_t v;float f;
    if(!initialized||!data)return;
    if(can_id!=c.rx_id){
        report("[RX OTRO ID] 0x%03X cmd=0x%02X DLC=%u (esperado ID 0x%03X)\r\n",can_id,dlc?data[0]:0,dlc,c.rx_id);
        return;
    }
    if(dlc!=8){report("[ERROR DLC] RX 0x%03X DLC=%u; esperado 8\r\n",can_id,dlc);return;}
    report("[RX] id=0x%03X data=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",can_id,
           data[0],data[1],data[2],data[3],data[4],data[5],data[6],data[7]);
    if(!awaiting){report("[AVISO] Respuesta no solicitada o tardia\r\n");return;}
    if(data[0]!=cmds[step]){
        report("[AVISO] Comando RX 0x%02X no coincide con esperado 0x%02X; no se consume consulta\r\n",data[0],cmds[step]);return;
    }
    if(cmds[step]==0xB4 && data[1]!=ids[step]){
        report("[AVISO] Indicador RX 0x%02X distinto al solicitado 0x%02X\r\n",data[1],ids[step]);return;
    }
    {
        uint8_t res=(cmds[step]==0xB4)?data[2]:data[1];
        if(res){report("[ERROR DRIVER] %s RES=0x%02X: %s\r\n",labels[step],res,result_desc(res));advance(now_ms);return;}
    }
    if(cmds[step]==0xB1){
        v=(uint32_t)data[4]|((uint32_t)data[5]<<8)|((uint32_t)data[6]<<16)|((uint32_t)data[7]<<24);
        report("[OK] Version firmware (valor crudo): %lu (0x%08lX)\r\n",(unsigned long)v,(unsigned long)v);
    } else if(cmds[step]==0xB2){fault_desc(data[2]);}
    else {
        v=(uint32_t)data[4]|((uint32_t)data[5]<<8)|((uint32_t)data[6]<<16)|((uint32_t)data[7]<<24);
        memcpy(&f,&v,sizeof f);
        if(step==2)report("[OK] Voltaje bus: %.3f V\r\n",(double)f);
        if(step==3)report("[OK] Temperatura driver: %.3f (unidad indicada por firmware)\r\n",(double)f);
        if(step==4)report("[OK] Temperatura motor: %.3f (unidad indicada por firmware)\r\n",(double)f);
        if(step==5)report("[OK] Velocidad eje de salida: %.3f RPM\r\n",(double)f);
    }
    advance(now_ms);
}
