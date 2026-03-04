#include "battery.hpp"

#include "main.h"

#include "SEGGER_RTT.h"

#include "stm32g0xx_hal.h"
#include "stm32g0xx_ll_gpio.h"

#include "cmsis_compiler.h"

#include <stdint.h>
#include <string.h>

// #define PRINT_RAW_DATA

enum class State : uint8_t
{ //
    Idle      = 0,
    Receiving = 1
};

// cyclic messages send by charger: 0x20, 0x26, 0x44, 0x48, 0x4c

// some responses from the battery are immediately followed by a fixed request by the charger
// (not implemented here but probably those are write responses where the written value is rechecked):
// 0x47 -> 0x42 ->
// 0x43 -> 0x80 ->
// 0x81 -> 0xB0 ->
// 0xB1 -> 0xB4 ->
// 0xB5 -> 0x4A ->
// 0x4B -> 0x48 ->
// 0x49 -> 0x44 ->
// 0x45 -> ????
// 0x83 -> 0x84 ->
// 0x85 -> 0x88 ->
// 0x89 -> 0x42 | 0x22 ->
// 0x23 -> 0x24
// 0x27 -> 0x24 ->
// 0x25 -> 0x20
// 0x03 -> 0x40
// 0x41 -> 0x00

// the following messages are mostly single byte requests and some well understood commands
enum class ReqTypes : uint8_t
{
    ReqType00                = 0x00, // seems to be a keepalive / not actually sent
    ReqType02_GetSetAddress  = 0x02, // 1 byte address, 10 bytes battery ID
    ReqType20                = 0x20, // single byte request
    ReqType22                = 0x22, // single byte request
    ReqType24                = 0x24, // single byte request
    ReqType40                = 0x40, // single byte request
    ReqType42_GetSmartInfo   = 0x42, // single byte request
    ReqType44_GetVoltage     = 0x44, // 3 byte request
    ReqType46_SetSmartConfig = 0x46, // 8 bytes config + 8 optional bytes
    ReqType4A                = 0x4A, // single byte request
    ReqType84                = 0x84, // single byte request
    ReqType88                = 0x88, // single byte request
    ReqTypeFC_Reboot         = 0xFC, // 2 byte request (possibly enters bootloader)
};

#define RespType(reqType) (static_cast<uint8_t>(reqType) + 1)

__PACKED_STRUCT MsgHeader
{
    uint8_t startingAA;
    uint8_t idSrc;
    uint8_t idDest;
    uint8_t len;
    uint8_t counter; // included in len
    uint8_t msgType; // included in len
};

__PACKED_STRUCT MsgTrailer
{
    uint8_t crcLsb;
    uint8_t crcMsb;
};

struct MsgBase
{
    virtual uint16_t Size() = 0;

    virtual uint8_t operator[](const int idx) const = 0;
};

template <typename PayloadType> __PACKED_STRUCT Message : public MsgBase
{
    Message(const ReqTypes msgType, PayloadType* const initPayload = nullptr)
        : msgType(static_cast<uint8_t>(msgType))
    {
        if (initPayload != nullptr)
        {
            payload = *initPayload;
        }
    }

    Message(const ReqTypes msgType, const PayloadType initPayload)
        : msgType(msgType)
        , payload(initPayload)
    {
    }

    uint16_t Size()
    {
        return 1 + sizeof(PayloadType);
    }

    uint8_t operator[](const int idx) const
    {
        return (&msgType)[idx];
    }

    uint8_t     msgType;
    PayloadType payload;
};

template <> __PACKED_STRUCT Message<void> : public MsgBase
{
    Message(const ReqTypes msgType)
        : msgType(static_cast<uint8_t>(msgType))
    {
    }

    uint16_t Size()
    {
        return 1;
    }

    virtual uint8_t operator[](const int idx) const
    {
        return msgType;
    }

    uint8_t msgType;
};

__PACKED_STRUCT PayloadGetSetAddress
{
    PayloadGetSetAddress()
        : address(0)
    {
        memset(id, 0, sizeof(id));
    }

    uint8_t address;
    uint8_t id[10];
};

__PACKED_STRUCT PayloadGetVoltage
{
    PayloadGetVoltage()
        : zero(0)
        , amount(1) // S10 charger uses 1
    {
    }

    uint8_t zero;   // always set to 0 by a S1500 charger
    uint8_t amount; // S1500 supports a max. of 7
};

__PACKED_STRUCT PayloadSmartConfig
{
    PayloadSmartConfig()
        : chargingCurrent_mA_01_Lsb(0)
        , chargingCurrent_mA_02(0)
        , chargingCurrent_mA_03_Msb(0)
        , storageVoltage_mV_Lsb(0)
        , storageVoltage_mV_Msb(0)
        , chargeVoltage_mV_Lsb(0)
        , chargeVoltage_mV_Msb(0)
        , dischargeTimeout_h(0)
    {
        // set default values seen in my own 1400 mAh batteries
        SetChargeVoltage(4200);
        SetChargingCurrent(1400);
        SetStorageVoltage(3900);

        // do not set a dischargeTimeout since value != 0 is later used to check
        // if the values were already received from the battery
    }

    bool IsValid() const
    {
        const uint8_t  dischargeTimeout = GetDischargeTimeout();
        const uint16_t storageVoltage   = GetStorageVoltage();
        const uint16_t chargeVoltage    = GetChargeVoltage();
        const uint32_t chargeCurrent    = GetChargingCurrent();

        if (((dischargeTimeout != DISCHARGE_TIMEOUT_DISABLED)    //
             && ((dischargeTimeout < MIN_DISCHARGE_TIMEOUT)      //
                 || (dischargeTimeout > MAX_DISCHARGE_TIMEOUT))) //
            || (storageVoltage < MIN_STORAGE_VOLTAGE)            //
            || (storageVoltage > MAX_STORAGE_VOLTAGE)            //
            || (chargeVoltage < MIN_CHARGING_VOLTAGE)            //
            || (chargeVoltage > MAX_CHARGING_VOLTAGE)            //
            || (chargeCurrent < MIN_CHARGING_CURRENT)            //
            || (chargeCurrent > MAX_CHARGING_CURRENT))
        {
            return false;
        }
        else
        {
            return true;
        }
    }

    void Invalidate()
    {
        dischargeTimeout_h = 0;
    }

    void SetChargingCurrent(uint32_t current_mA)
    {
        if (current_mA < MIN_CHARGING_CURRENT)
        {
            current_mA = MIN_CHARGING_CURRENT;
        }
        else if (current_mA > MAX_CHARGING_CURRENT)
        {
            current_mA = MAX_CHARGING_CURRENT;
        }

        chargingCurrent_mA_01_Lsb = current_mA;
        chargingCurrent_mA_02     = current_mA >> 8;
        chargingCurrent_mA_03_Msb = current_mA >> 16;
    }

    uint32_t GetChargingCurrent() const
    {
        uint32_t current_mA;

        current_mA = chargingCurrent_mA_01_Lsb;
        current_mA += chargingCurrent_mA_02 << 8;
        current_mA += chargingCurrent_mA_03_Msb << 16;

        return current_mA;
    }

    void SetStorageVoltage(uint16_t voltage_mV)
    {
        if (voltage_mV < MIN_STORAGE_VOLTAGE)
        {
            voltage_mV = MIN_STORAGE_VOLTAGE;
        }
        else if (voltage_mV > MAX_STORAGE_VOLTAGE)
        {
            voltage_mV = MAX_STORAGE_VOLTAGE;
        }

        storageVoltage_mV_Lsb = voltage_mV;
        storageVoltage_mV_Msb = voltage_mV >> 8;
    }

    uint16_t GetStorageVoltage() const
    {
        uint16_t voltage_mV;

        voltage_mV = storageVoltage_mV_Lsb;
        voltage_mV += storageVoltage_mV_Msb << 8;

        return voltage_mV;
    }

    void SetChargeVoltage(uint16_t voltage_mV)
    {
        if (voltage_mV < MIN_CHARGING_VOLTAGE)
        {
            voltage_mV = MIN_CHARGING_VOLTAGE;
        }
        else if (voltage_mV > MAX_CHARGING_VOLTAGE)
        {
            voltage_mV = MAX_CHARGING_VOLTAGE;
        }

        chargeVoltage_mV_Lsb = voltage_mV;
        chargeVoltage_mV_Msb = voltage_mV >> 8;
    }

    uint16_t GetChargeVoltage() const
    {
        uint16_t voltage_mV;

        voltage_mV = chargeVoltage_mV_Lsb;
        voltage_mV += chargeVoltage_mV_Msb << 8;

        return voltage_mV;
    }

    void SetDischargeTimeout(uint8_t timeout_h)
    {
        if (timeout_h == DISCHARGE_TIMEOUT_DISABLED)
        {
            // discharge timeout disabled
        }
        else if (timeout_h < MIN_DISCHARGE_TIMEOUT)
        {
            timeout_h = MIN_DISCHARGE_TIMEOUT;
        }
        else if (timeout_h > MAX_DISCHARGE_TIMEOUT)
        {
            timeout_h = MAX_DISCHARGE_TIMEOUT;
        }

        dischargeTimeout_h = timeout_h;
    }

    uint8_t GetDischargeTimeout() const
    {
        return dischargeTimeout_h;
    }

    // charging current is fixed at 1400 since I only have 1400 mAh batteries
    static constexpr uint32_t MIN_CHARGING_CURRENT = 1400;
    static constexpr uint32_t MAX_CHARGING_CURRENT = 1400;

    static constexpr uint16_t MIN_STORAGE_VOLTAGE = 3700;
    static constexpr uint16_t MAX_STORAGE_VOLTAGE = 3900;

    static constexpr uint16_t MIN_CHARGING_VOLTAGE = 4100;
    static constexpr uint16_t MAX_CHARGING_VOLTAGE = 4200;

    static constexpr uint8_t MIN_DISCHARGE_TIMEOUT      = 12;
    static constexpr uint8_t MAX_DISCHARGE_TIMEOUT      = 240;
    static constexpr uint8_t DISCHARGE_TIMEOUT_DISABLED = 0xFF;

private:
    uint8_t chargingCurrent_mA_01_Lsb;
    uint8_t chargingCurrent_mA_02;
    uint8_t chargingCurrent_mA_03_Msb;

    uint8_t storageVoltage_mV_Lsb;
    uint8_t storageVoltage_mV_Msb;

    uint8_t chargeVoltage_mV_Lsb;
    uint8_t chargeVoltage_mV_Msb;

    uint8_t dischargeTimeout_h;
};

#define printf(s, ...) SEGGER_RTT_printf(0, s, ##__VA_ARGS__)

#define SZ_MSG_TYPE sizeof(uint8_t)

#define SZ_MSG_HDR sizeof(MsgHeader)

#define SZ_MSG_TRL sizeof(MsgTrailer)

#define SZ_MSG_MIN (SZ_MSG_HDR + SZ_MSG_TRL)

#define SZ_PAYLOAD(len) ((len < (SZ_MSG_HDR + SZ_MSG_TRL)) ? 0 : (len - SZ_MSG_HDR - SZ_MSG_TRL))

#define SZ_MSG_MAX 300

#define TX_INTERVAL 250

#define RX_TIMEOUT 3500

#define BUTTON_DEBOUNCE_MS 50

// Only if you press the button inside this timeframe the counter is incremented. Otherwise (on the first press) the
// current counter is only displayed and not modified (but it is still applied to the battery if necessary)
#define BUTTON_TIMEOUT_MS 1000

#define BLINK_SPEED_MS 250

#define COMMIT_CONFIG_AFTER_MS 3000

#define ROUND_UP(x, n) ((((x) + (n) - 1) / (n)) * (n))

extern UART_HandleTypeDef huart1;

static State _state = State::Idle;

static uint16_t _numRx = 0xFFFFu;
static uint8_t  _rxBuf[SZ_MSG_MAX];
static uint8_t  _txBuf[SZ_MSG_MAX];

static const uint8_t _myAddr   = 1;
static uint8_t       _battAddr = 0;

static uint8_t _msgCounter = 42;

static uint32_t _lastTxTime = 0;
static uint32_t _lastRxTime = 0;

static Message<PayloadGetSetAddress> _msgGetSetAddress(ReqTypes::ReqType02_GetSetAddress);
static Message<PayloadSmartConfig>   _msgSmartConfig(ReqTypes::ReqType46_SetSmartConfig);
// static Message<void>                 _msgZero(ReqType00);
// static Message<uint8_t>              _msgReboot(ReqTypeFC_Reboot, 0xCA); // second byte is the magic value 0xCA

static MsgBase* _cyclicMessages[] = {
    &_msgGetSetAddress,
    // new Message<void>(ReqTypes::ReqType20), // battery just responds with 05 00 for 20, 22 and 24
    // new Message<void>(ReqTypes::ReqType22),
    // new Message<void>(ReqTypes::ReqType24),
    new Message<void>(ReqTypes::ReqType40),
    new Message<void>(ReqTypes::ReqType42_GetSmartInfo),
    new Message<PayloadGetVoltage>(ReqTypes::ReqType44_GetVoltage),
    new Message<void>(ReqTypes::ReqType4A),
    new Message<void>(ReqTypes::ReqType84),
    new Message<void>(ReqTypes::ReqType88),
    // &_msgZero,
    // &_msgReboot
};

#define NUM_CYCLIC_MESSAGES (sizeof(_cyclicMessages) / sizeof(_cyclicMessages[0]))

enum class ConfigState : uint8_t
{
    Idle = 0,
    BlinkingPending,
    BlinkingOn,
    BlinkingOff,
    BlinkingDone,
    ConfigPending,
    ConfigWriting
};

static uint8_t _currentMessage = 0;

static uint32_t _lastRelease        = 0;
static uint32_t _lastReleaseHandled = 0;

static uint8_t _autostoreTime_h = 0;
static uint8_t _blinkedTimes    = 0;

// initially wait for the configuration to be read out from the battery
static ConfigState _configState = ConfigState::ConfigWriting;
static uint32_t    _configTicks = 0;

extern "C"
{
    void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
    {
        if (BUTTON_1_Pin == GPIO_Pin)
        {
            _lastRelease = HAL_GetTick();
        }
    }

    void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
    {
        if (BUTTON_1_Pin == GPIO_Pin)
        {
            // invalidate last release
            _lastRelease = _lastReleaseHandled;
        }
    }

    void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
    {
        if (&huart1 == huart)
        {
            if (huart->ErrorCode & HAL_UART_ERROR_RTO)
            {
                if (State::Receiving == _state)
                {
                    if (huart->RxXferCount < sizeof(_rxBuf))
                    {
                        _numRx = sizeof(_rxBuf) - huart->RxXferCount;
                    }
                    else
                    {
                        // set error
                        _numRx = 0xFFFEu;
                    }
                }
            }
        }
    }

} // extern "C"

static void SetLed(const bool on)
{
    HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void SetConfigState(const ConfigState configState, const uint32_t now = HAL_GetTick())
{
    _configTicks = now;

    if (_configState != configState)
    {
        printf("_configState = %u\n", static_cast<unsigned>(configState));
        _configState = configState;
    }
}

static uint8_t* EscapeChar(uint8_t ch, uint8_t* dest)
{
    if (0xAA == ch)
    {
        *dest = 0xAA;
        dest++;
    }

    *dest = ch;
    dest++;

    return dest;
}

static uint16_t DeEscapeMsg(uint8_t* const msg, const uint16_t len)
{
    uint16_t w = 1;

    if ((len > SZ_MSG_MAX) || (len < SZ_MSG_MIN))
    {
        return 0;
    }

    for (uint16_t rr = 1; rr < len; rr++, w++)
    {
        if (0xAA == msg[rr])
        {
            rr++;

            if (rr >= len)
            {
                break;
            }
        }

        msg[w] = msg[rr];
    }

    return w;
}

static int PackageMessageToBatt(MsgBase& msg, uint8_t* const dest)
{
    uint8_t* wrDest = dest;

    *wrDest = 0xAA;
    wrDest++;

    wrDest = EscapeChar(_myAddr, wrDest);
    wrDest = EscapeChar(_battAddr, wrDest);
    wrDest = EscapeChar(msg.Size() + 1, wrDest);

    // increment by some amount, in the real target this is incremented in
    // system tick handler
    _msgCounter = HAL_GetTick();

    const uint8_t oddEvenSwitched = (_msgCounter & 0xfd) + 1;
    wrDest                        = EscapeChar(oddEvenSwitched, wrDest);

    uint16_t checksum = _myAddr + _battAddr + msg.Size() + 1 + oddEvenSwitched;

    uint8_t obfuscXor = (_msgCounter & 0xfd) + 0x89;

    for (uint16_t ii = 0; ii < msg.Size(); ii++)
    {
        const uint8_t obfuscByte = obfuscXor ^ msg[ii];
        wrDest                   = EscapeChar(obfuscByte, wrDest);

        checksum  = obfuscByte + checksum;
        obfuscXor = oddEvenSwitched ^ (oddEvenSwitched + obfuscXor);
    }

    wrDest = EscapeChar(checksum, wrDest);
    wrDest = EscapeChar(checksum >> 8, wrDest);

    return wrDest - dest;
}

#ifdef BOOTLOADER_TEST

static uint8_t _btlSrc = 1;
static uint8_t _btlDst = 2;

static int PackageMessageToBtl(MsgBase& msg, uint8_t* const dest)
{
    uint8_t  nextCh;
    uint8_t* wrDest   = dest;
    uint8_t  checksum = 0;

#if 0
    *wrDest = 0x01;
    wrDest++;

    *wrDest = msg.Size() + 4; // AA, src/dest, size, msg, crc
    wrDest++;
#endif

    *wrDest = 0xAA;
    wrDest++;

    nextCh = (_btlSrc & 0xF) << 4;
    nextCh |= _btlDst & 0xF;
    checksum += nextCh;
    wrDest = EscapeChar(nextCh, wrDest);

    nextCh = msg.Size();
    checksum += nextCh;
    wrDest = EscapeChar(nextCh, wrDest);

    for (uint16_t ii = 0; ii < msg.Size(); ii++)
    {
        checksum += msg[ii];
        wrDest = EscapeChar(msg[ii], wrDest);
    }

    wrDest = EscapeChar(checksum, wrDest);

    return wrDest - dest;
}

#endif

static uint16_t DecodeMessage(uint8_t* const msg, const uint16_t len)
{
    if ((len > SZ_MSG_MAX) || (len < SZ_MSG_MIN))
    {
        return 0;
    }

    const MsgHeader* msgHdr = (MsgHeader*)msg;

    uint16_t checksum = msgHdr->idSrc + msgHdr->idDest + msgHdr->len + msgHdr->counter;

    uint8_t xorVal = (msgHdr->counter - 1 + 0x89);

    for (uint16_t ii = (SZ_MSG_HDR - SZ_MSG_TYPE); ii < len - SZ_MSG_TRL; ii++)
    {
        checksum = checksum + msg[ii];
        msg[ii]  = xorVal ^ msg[ii];
        xorVal   = msgHdr->counter ^ (msgHdr->counter + xorVal);
    }

    const MsgTrailer* msgTrl = (MsgTrailer*)&msg[len - SZ_MSG_TRL];

    if ((msgTrl->crcLsb != (checksum & 0xFF)) || (msgTrl->crcMsb != (checksum >> 8)))
    {
        printf("calc: %04x != recv: %04x\n", checksum, msgTrl->crcLsb + (msgTrl->crcMsb << 8));

        printf("Dropped:");
        for (uint16_t ii = 0; ii < len; ii++)
        {
            printf(" %02x", msg[ii]);
        }
        printf("\n");
        for (uint16_t ii = 0; ii < len; ii++)
        {
            printf("%c", msg[ii]);
        }
        printf("\n");

        return 0;
    }

    return len;
}

static void ParseMessage(uint8_t* const msg, const uint16_t len)
{
    const uint16_t payloadSize = len - SZ_MSG_MIN;

    if ((len > SZ_MSG_MAX) || (len < SZ_MSG_MIN))
    {
        return;
    }

    MsgHeader* msgHdr = (MsgHeader*)msg;

    switch (msgHdr->msgType)
    {
    case RespType(ReqTypes::ReqType00):
        // seems to be some kind of keepalive without actual payload
        break;

    case RespType(ReqTypes::ReqType02_GetSetAddress):
        if (payloadSize == sizeof(_msgGetSetAddress.payload.id))
        {
            // battery ID received - copy to 0x02 message
            memcpy(_msgGetSetAddress.payload.id, &msg[SZ_MSG_HDR], sizeof(_msgGetSetAddress.payload.id));

            // request the battery to use address 0x16
            _msgGetSetAddress.payload.address = 0x16;

            // remember the address last received from the battery as the
            // destination address
            _battAddr = msgHdr->idSrc;
        }
        else
        {
            printf("0x03: wrong size\n");
        }
        break;

    case RespType(ReqTypes::ReqType20):
        // 2 byte value
        // 2 byte value
        // 2 byte value
        // 2 byte value
        // 1 byte value
        // 1 byte value
        // 1 byte value
        // 4 byte value
        break;

    case RespType(ReqTypes::ReqType22):
        break;

    case RespType(ReqTypes::ReqType24):
        break;

    case RespType(ReqTypes::ReqType40):
        // 8 single bytes handled in a loop
        // 1 byte value
        // 1 byte value
        // 1 byte value
        // 1 byte value
        // 1 optional byte
        break;

    case RespType(ReqTypes::ReqType42_GetSmartInfo):
        // may include other data - could be fault history
        if (payloadSize >= sizeof(PayloadSmartConfig))
        {
            PayloadSmartConfig* smartCfg = reinterpret_cast<PayloadSmartConfig*>(&msg[SZ_MSG_HDR]);

            const uint16_t chargeVoltage_mV   = smartCfg->GetChargeVoltage();
            const uint32_t chargingCurrent_mA = smartCfg->GetChargingCurrent();
            const uint16_t storageVoltage_mV  = smartCfg->GetStorageVoltage();
            const uint16_t dischargeTimeout_h = smartCfg->GetDischargeTimeout();

            printf(
                "charge to %u mV @ %lu mA, discharge to %u mV after %u h\n",
                chargeVoltage_mV,
                chargingCurrent_mA,
                storageVoltage_mV,
                dischargeTimeout_h);

            _msgSmartConfig.payload = *smartCfg;

            if (ConfigState::ConfigWriting == _configState)
            {
                if ((_autostoreTime_h == 0) || (_autostoreTime_h == dischargeTimeout_h))
                {
                    _autostoreTime_h = dischargeTimeout_h;

                    SetLed(true);
                    SetConfigState(ConfigState::Idle);
                }
                else
                {
                    SetConfigState(ConfigState::BlinkingPending);
                }
            }
        }
        else
        {
            printf("0x43: wrong size\n");
        }
        break;

    case RespType(ReqTypes::ReqType44_GetVoltage):
        if ((len - SZ_MSG_MIN) >= 11)
        {
            uint8_t items = ((len - SZ_MSG_MIN) - 9) / 2;

            for (uint16_t ii = 0; ii < items; ii++)
            {
                uint16_t voltage;

                voltage = msg[SZ_MSG_HDR + 2 + ii * 2];
                voltage |= msg[SZ_MSG_HDR + 2 + ii * 2 + 1] << 8u;

                printf("V%u=%u mV ", ii, voltage);
            }
            printf("\n");
        }
        else
        {
            printf("0x45: wrong size\n");
        }
        break;

    case RespType(ReqTypes::ReqType46_SetSmartConfig):
        // no payload - just acknowledges the written configuration
        break;

    case RespType(ReqTypes::ReqType4A):
        break;

    case RespType(ReqTypes::ReqType84):
        // 2 byte value
        // byte value
        // byte value
        // byte value
        // byte value
        // byte value
        // byte value
        // byte value
        // byte value
        // 16 bytes (maybe string)
        // optional byte
        break;

    case RespType(ReqTypes::ReqType88):
        // byte value (checked for >= 240)
        // 2 byte value
        // 2 byte value
        // 2 byte value
        // 2 byte value
        // 4 byte value
        // 2 byte value
        // 2 byte value
        // byte value
        // byte value
        // byte value
        // byte value
        // byte value
        // byte value
        break;

    case RespType(ReqTypes::ReqTypeFC_Reboot):
        // no payload
        break;

    default:
        printf("unknown response type: %02x\n", msgHdr->msgType);
        break;
    }
}

static void Restart()
{
    if (_configState != ConfigState::Idle)
    {
        if (_configState < ConfigState::BlinkingDone)
        {
            // only restart when we are not currently blinking out the auto store config
            return;
        }
    }

    printf("Restart\n");

    SetLed(false);

    HAL_UART_Abort(&huart1);

    LL_GPIO_SetPinMode(ONEWIRE_GPIO_Port, ONEWIRE_Pin, LL_GPIO_MODE_INPUT);

    _state                            = State::Idle;
    _numRx                            = 0xFFFFu;
    _battAddr                         = 0;
    _msgGetSetAddress.payload.address = 0;

    memset(_msgGetSetAddress.payload.id, 0, sizeof(_msgGetSetAddress.payload.id));

    _msgSmartConfig.payload.Invalidate();

    HAL_Delay(500);

    LL_GPIO_SetPinMode(ONEWIRE_GPIO_Port, ONEWIRE_Pin, LL_GPIO_MODE_ALTERNATE);

    HAL_Delay(100);

    _lastRxTime = HAL_GetTick();

    // get the current value from the battery again
    _autostoreTime_h = 0;
    SetConfigState(ConfigState::ConfigWriting, _lastRxTime);
}

void battery_init()
{
    HAL_UART_ReceiverTimeout_Config(&huart1,
                                    huart1.Init.BaudRate / 10); // 100 ms
    HAL_UART_EnableReceiverTimeout(&huart1);
}

void battery_main()
{
    const uint32_t now         = HAL_GetTick();
    const uint32_t lastRelease = _lastRelease;

    if ((_lastReleaseHandled != lastRelease) && ((now - lastRelease) > BUTTON_DEBOUNCE_MS))
    {
        // The button was pressed

        if ((_autostoreTime_h != 0) && (lastRelease - _lastReleaseHandled) < BUTTON_TIMEOUT_MS)
        {
            // Only increment when we already received an autostore time from the battery
            // and the button was pressed again before the timeout the autostore time is incremented

            _autostoreTime_h += 24;
            _autostoreTime_h = ROUND_UP(_autostoreTime_h, 24);

            if (_autostoreTime_h > PayloadSmartConfig::MAX_DISCHARGE_TIMEOUT)
            {
                _autostoreTime_h = 24;
            }
        }

        _lastReleaseHandled = lastRelease;

        SetLed(false);

        if (_autostoreTime_h != 0)
        {
            SetConfigState(ConfigState::BlinkingPending, now);
        }
        else
        {
            // try to read the current setting again
            SetConfigState(ConfigState::ConfigWriting, now);
        }
    }

    switch (_configState)
    {
    case ConfigState::BlinkingPending:
        if ((now - _configTicks) > (BUTTON_TIMEOUT_MS + 10))
        {
            _blinkedTimes = 0;
            SetLed(true);
            SetConfigState(ConfigState::BlinkingOn, now);
        }
        break;

    case ConfigState::BlinkingOn:
        if ((now - _configTicks) > BLINK_SPEED_MS)
        {
            SetLed(false);
            _blinkedTimes++;
            SetConfigState(ConfigState::BlinkingOff, now);
        }
        break;

    case ConfigState::BlinkingOff:
        if (_blinkedTimes >= (ROUND_UP(_autostoreTime_h, 24) / 24))
        {
            SetLed(false);
            _blinkedTimes = 0;
            SetConfigState(ConfigState::BlinkingDone, now);
        }
        else if ((now - _configTicks) > BLINK_SPEED_MS)
        {
            SetLed(true);
            SetConfigState(ConfigState::BlinkingOn, now);
        }
        break;

    case ConfigState::BlinkingDone:
        if ((now - _configTicks) > COMMIT_CONFIG_AFTER_MS)
        {
            SetConfigState(ConfigState::ConfigPending, now);
        }
        break;

    case ConfigState::Idle:
    case ConfigState::ConfigPending:
    case ConfigState::ConfigWriting:
        break;
    }

    if ((now - _lastRxTime) > RX_TIMEOUT)
    {
        Restart();
    }

    if ((State::Idle == _state) && (static_cast<int32_t>(now - _lastTxTime) > TX_INTERVAL))
    {
        _lastTxTime = now;

        MsgBase* msgToSend = nullptr;

        if (0 == _battAddr)
        {
            msgToSend = &_msgGetSetAddress;
        }
        else if (
            (ConfigState::ConfigPending == _configState)
            // smart config already received from battery?
            && _msgSmartConfig.payload.IsValid())
        {
            // is it zero or the same value we want to set
            if ((0 == _autostoreTime_h) || (_msgSmartConfig.payload.GetDischargeTimeout() == _autostoreTime_h))
            {
                // nothing to do - we are done when smart config is next read successfully
                printf("Skipping setting autostore timeout to %u h\n", _autostoreTime_h);
            }
            else
            {
                printf("Setting autostore timeout to %u h\n", _autostoreTime_h);

                _msgSmartConfig.payload.SetDischargeTimeout(_autostoreTime_h);

                // set the value again here since it might have been changed by the setter if it was out of range for
                // some ominous reason
                _autostoreTime_h = _msgSmartConfig.payload.GetDischargeTimeout();

                msgToSend = &_msgSmartConfig;
            }

            // set to ConfigWriting in any case since we check that on the next config read
            SetConfigState(ConfigState::ConfigWriting, now);
        }

        if (nullptr == msgToSend)
        {
            msgToSend = _cyclicMessages[_currentMessage];

            _currentMessage++;

            if (_currentMessage >= NUM_CYCLIC_MESSAGES)
            {
                _currentMessage = 0;
            }
        }

#if 0
        // magic command that is sent by the charger during startup
        uint8_t init[3] = { 0xa5, 0x5a, 0xac };
        HAL_UART_Transmit(&huart1, init, 3, HAL_MAX_DELAY);
#else

        printf("Tx:");
        for (uint16_t ii = 0; ii < msgToSend->Size(); ii++)
        {
            const uint8_t ch = (*msgToSend)[ii];
            printf(" %02x", ch);
        }
        printf("\n");

        const uint16_t txSize = PackageMessageToBatt(*msgToSend, _txBuf);

#ifdef PRINT_RAW_DATA
        printf("Tx:");
        for (uint16_t ii = 0; ii < txSize; ii++)
        {
            printf(" %02x", _txBuf[ii]);
        }
        printf("\n");
#endif

        HAL_UART_Abort(&huart1);
        HAL_Delay(2);
        HAL_UART_Transmit(&huart1, _txBuf, txSize, HAL_MAX_DELAY);

#endif

        HAL_Delay(2);
        HAL_UART_Abort(&huart1);

        _state = State::Receiving;
        _numRx = 0xFFFFu;
        HAL_UART_Receive_IT(&huart1, _rxBuf, sizeof(_rxBuf));
    }
    else if (_numRx != 0xFFFFu)
    {
        HAL_UART_Abort(&huart1);

        _state = State::Idle;

        if (_numRx > sizeof(_rxBuf))
        {
            _numRx = 0;
        }

#ifdef PRINT_RAW_DATA
        printf("Rx:");
        for (uint16_t ii = 0; ii < _numRx; ii++)
        {
            printf(" %02x", _rxBuf[ii]);
        }
        printf("\n");
#endif

        _numRx = DeEscapeMsg(_rxBuf, _numRx);
        _numRx = DecodeMessage(_rxBuf, _numRx);

        if (_numRx)
        {
            _lastRxTime = now;

            printf("Rx:");
            for (uint16_t ii = 0; ii < _numRx; ii++)
            {
                printf(" %02x", _rxBuf[ii]);
            }
            printf("\n");

#ifdef PRINT_RAW_DATA
            for (uint16_t ii = 0; ii < _numRx; ii++)
            {
                printf("%c", _rxBuf[ii]);
            }
            printf("\n");
#endif

            ParseMessage(_rxBuf, _numRx);
        }

        _numRx = 0xFFFFu;
    }
}
