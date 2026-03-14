/*
 * virtual_com.c
 *
 *  Created on: 31-Jan-2024
 *      Author: Administrator
 */
#include "virtual_com.h"
#include "Tonhe.h"
#include "delay.h"
#include "PLC.h"
#include "OCPP.h"
#include "HMI.h"

#if (defined(FSL_FEATURE_SOC_SYSMPU_COUNT) && (FSL_FEATURE_SOC_SYSMPU_COUNT > 0U))
#include "fsl_sysmpu.h"
#endif /* FSL_FEATURE_SOC_SYSMPU_COUNT */

#if ((defined FSL_FEATURE_SOC_USBPHY_COUNT) && (FSL_FEATURE_SOC_USBPHY_COUNT > 0U))
#include "usb_phy.h"
#endif
#if defined(FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED) && (FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED > 0U) && \
    defined(USB_DEVICE_CONFIG_KEEP_ALIVE_MODE) && (USB_DEVICE_CONFIG_KEEP_ALIVE_MODE > 0U) &&             \
    defined(FSL_FEATURE_USB_KHCI_USB_RAM) && (FSL_FEATURE_USB_KHCI_USB_RAM > 0U)
extern uint8_t USB_EnterLowpowerMode(void);
#endif
/*******************************************************************************
 * Definitions
 ******************************************************************************/
#include "CAN.h"
#include "modbus.h"
/*******************************************************************************
 * Prototypes
 ******************************************************************************/
uint8_t intToAscii(char);
void display(const uint8_t*, uint8_t);
void displaydecimaldata8bit(uint8_t*, uint8_t);
void displaydecimaldata16bit(uint16_t*, uint8_t);
void displaydecimaldata32bit(uint32_t*, uint8_t);
void displaydecimaldata64bit(uint64_t*, uint8_t);
void APPTask(void);
void APPInit(void);
void BOARD_InitHardware(void);
void USB_DeviceClockInit(void);
void USB_DeviceIsrEnable(void);
#if USB_DEVICE_CONFIG_USE_TASK
void USB_DeviceTaskFn(void *deviceHandle);
#endif

void BOARD_DbgConsole_Deinit(void);
void BOARD_DbgConsole_Init(void);
usb_status_t USB_DeviceCdcVcomCallback(class_handle_t handle, uint32_t event, void *param);
usb_status_t USB_DeviceCallback(usb_device_handle handle, uint32_t event, void *param);

/*******************************************************************************
 * Variables
 ******************************************************************************/
extern usb_device_endpoint_struct_t g_UsbDeviceCdcVcomDicEndpoints[];
extern usb_device_class_struct_t g_UsbDeviceCdcVcomConfig;
/* Data structure of virtual com device */
usb_cdc_vcom_struct_t s_cdcVcom;

/* Line coding of cdc device */
USB_DMA_INIT_DATA_ALIGN(USB_DATA_ALIGN_SIZE)
static uint8_t s_lineCoding[LINE_CODING_SIZE] = {
    /* E.g. 0x00,0xC2,0x01,0x00 : 0x0001C200 is 115200 bits per second */
    (LINE_CODING_DTERATE >> 0U) & 0x000000FFU,
    (LINE_CODING_DTERATE >> 8U) & 0x000000FFU,
    (LINE_CODING_DTERATE >> 16U) & 0x000000FFU,
    (LINE_CODING_DTERATE >> 24U) & 0x000000FFU,
    LINE_CODING_CHARFORMAT,
    LINE_CODING_PARITYTYPE,
    LINE_CODING_DATABITS};

/* Abstract state of cdc device */
USB_DMA_INIT_DATA_ALIGN(USB_DATA_ALIGN_SIZE)
static uint8_t s_abstractState[COMM_FEATURE_DATA_SIZE] = {(STATUS_ABSTRACT_STATE >> 0U) & 0x00FFU,
                                                          (STATUS_ABSTRACT_STATE >> 8U) & 0x00FFU};

/* Country code of cdc device */
USB_DMA_INIT_DATA_ALIGN(USB_DATA_ALIGN_SIZE)
static uint8_t s_countryCode[COMM_FEATURE_DATA_SIZE] = {(COUNTRY_SETTING >> 0U) & 0x00FFU,
                                                        (COUNTRY_SETTING >> 8U) & 0x00FFU};

/* CDC ACM information */
USB_DMA_NONINIT_DATA_ALIGN(USB_DATA_ALIGN_SIZE) static usb_cdc_acm_info_t s_usbCdcAcmInfo;
/* Data buffer for receiving and sending*/
USB_DMA_NONINIT_DATA_ALIGN(USB_DATA_ALIGN_SIZE) static uint8_t s_currRecvBuf[DATA_BUFF_SIZE];
USB_DMA_NONINIT_DATA_ALIGN(USB_DATA_ALIGN_SIZE) static uint8_t s_currSendBuf[DATA_BUFF_SIZE];
USB_DMA_NONINIT_DATA_ALIGN(USB_DATA_ALIGN_SIZE) static uint8_t receivedInput[DATA_BUFF_SIZE];
uint8_t lastreceivedInput;
volatile static uint32_t s_recvSize = 0;
volatile static uint32_t s_sendSize = 0;
uint16_t voltageInput = 0;
uint16_t currentInput = 0;
bool bypassflag = 0;
bool onetimeinputdetection[30] = {0};
static uint8_t currentInputdigit[3];
static uint8_t voltageInputdigit[3];

/* USB device class information */
static usb_device_class_config_struct_t s_cdcAcmConfig[1] = {{
    USB_DeviceCdcVcomCallback,
    0,
    &g_UsbDeviceCdcVcomConfig,
}};

/* USB device class configuration information */
static usb_device_class_config_list_struct_t s_cdcAcmConfigList = {
    s_cdcAcmConfig,
    USB_DeviceCallback,
    1,
};

#if defined(FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED) && (FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED > 0U) && \
    defined(USB_DEVICE_CONFIG_KEEP_ALIVE_MODE) && (USB_DEVICE_CONFIG_KEEP_ALIVE_MODE > 0U) &&             \
    defined(FSL_FEATURE_USB_KHCI_USB_RAM) && (FSL_FEATURE_USB_KHCI_USB_RAM > 0U)
volatile static uint8_t s_waitForDataReceive = 0;
volatile static uint8_t s_comOpen            = 0;
#endif
/*******************************************************************************
 * Code
 ******************************************************************************/

void USB_OTG1_IRQHandler(void)
{
    USB_DeviceEhciIsrFunction(s_cdcVcom.deviceHandle);
}

void USB_DeviceClockInit(void)
{
    usb_phy_config_struct_t phyConfig = {
        BOARD_USB_PHY_D_CAL,
        BOARD_USB_PHY_TXCAL45DP,
        BOARD_USB_PHY_TXCAL45DM,
    };

    CLOCK_EnableUsbhs0PhyPllClock(kCLOCK_Usbphy480M, 480000000U);
    CLOCK_EnableUsbhs0Clock(kCLOCK_Usb480M, 480000000U);
    USB_EhciPhyInit(CONTROLLER_ID, BOARD_XTAL0_CLK_HZ, &phyConfig);
}
void USB_DeviceIsrEnable(void)
{
    uint8_t irqNumber;

    uint8_t usbDeviceEhciIrq[] = USBHS_IRQS;
    irqNumber                  = usbDeviceEhciIrq[CONTROLLER_ID - kUSB_ControllerEhci0];

    /* Install isr, set priority, and enable IRQ. */
    NVIC_SetPriority((IRQn_Type)irqNumber, USB_DEVICE_INTERRUPT_PRIORITY);
    EnableIRQ((IRQn_Type)irqNumber);
}
#if USB_DEVICE_CONFIG_USE_TASK
void USB_DeviceTaskFn(void *deviceHandle)
{
    USB_DeviceEhciTaskFunction(deviceHandle);
}
#endif
/*!
 * @brief CDC class specific callback function.
 *
 * This function handles the CDC class specific requests.
 *
 * @param handle          The CDC ACM class handle.
 * @param event           The CDC ACM class event type.
 * @param param           The parameter of the class specific request.
 *
 * @return A USB error code or kStatus_USB_Success.
 */
usb_status_t USB_DeviceCdcVcomCallback(class_handle_t handle, uint32_t event, void *param)
{
#if ((defined USB_DEVICE_CONFIG_CDC_CIC_EP_DISABLE) && (USB_DEVICE_CONFIG_CDC_CIC_EP_DISABLE > 0U))
#else
    uint32_t len;
#endif
    uint8_t *uartBitmap;
    usb_device_cdc_acm_request_param_struct_t *acmReqParam;
    usb_device_endpoint_callback_message_struct_t *epCbParam;
    usb_status_t error          = kStatus_USB_InvalidRequest;
    usb_cdc_acm_info_t *acmInfo = &s_usbCdcAcmInfo;
    acmReqParam                 = (usb_device_cdc_acm_request_param_struct_t *)param;
    epCbParam                   = (usb_device_endpoint_callback_message_struct_t *)param;
    switch (event)
    {
        case kUSB_DeviceCdcEventSendResponse:
        {
            if ((epCbParam->length != 0) &&
                (0U == (epCbParam->length % g_UsbDeviceCdcVcomDicEndpoints[0].maxPacketSize)))
            {
                /* If the last packet is the size of endpoint, then send also zero-ended packet,
                 ** meaning that we want to inform the host that we do not have any additional
                 ** data, so it can flush the output.
                 */
                error = USB_DeviceCdcAcmSend(handle, USB_CDC_VCOM_BULK_IN_ENDPOINT, NULL, 0);
            }
            else if ((1U == s_cdcVcom.attach) && (1U == s_cdcVcom.startTransactions))
            {
                if ((epCbParam->buffer != NULL) || ((epCbParam->buffer == NULL) && (epCbParam->length == 0)))
                {
                    /* User: add your own code for send complete event */
                    /* Schedule buffer for next receive event */
                    error = USB_DeviceCdcAcmRecv(handle, USB_CDC_VCOM_BULK_OUT_ENDPOINT, s_currRecvBuf,
                                                 g_UsbDeviceCdcVcomDicEndpoints[1].maxPacketSize);
#if defined(FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED) && (FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED > 0U) && \
    defined(USB_DEVICE_CONFIG_KEEP_ALIVE_MODE) && (USB_DEVICE_CONFIG_KEEP_ALIVE_MODE > 0U) &&             \
    defined(FSL_FEATURE_USB_KHCI_USB_RAM) && (FSL_FEATURE_USB_KHCI_USB_RAM > 0U)
                    s_waitForDataReceive = 1;
                    USB0->INTEN &= ~USB_INTEN_SOFTOKEN_MASK;
#endif
                }
            }
            else
            {
            }
        }
        break;
        case kUSB_DeviceCdcEventRecvResponse:
        {
            if ((1U == s_cdcVcom.attach) && (1U == s_cdcVcom.startTransactions))
            {
                s_recvSize = epCbParam->length;
                error      = kStatus_USB_Success;

#if defined(FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED) && (FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED > 0U) && \
    defined(USB_DEVICE_CONFIG_KEEP_ALIVE_MODE) && (USB_DEVICE_CONFIG_KEEP_ALIVE_MODE > 0U) &&             \
    defined(FSL_FEATURE_USB_KHCI_USB_RAM) && (FSL_FEATURE_USB_KHCI_USB_RAM > 0U)
                s_waitForDataReceive = 0;
                USB0->INTEN |= USB_INTEN_SOFTOKEN_MASK;
#endif
                if (0U == s_recvSize)
                {
                    /* Schedule buffer for next receive event */
                    error = USB_DeviceCdcAcmRecv(handle, USB_CDC_VCOM_BULK_OUT_ENDPOINT, s_currRecvBuf,
                                                 g_UsbDeviceCdcVcomDicEndpoints[1].maxPacketSize);
#if defined(FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED) && (FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED > 0U) && \
    defined(USB_DEVICE_CONFIG_KEEP_ALIVE_MODE) && (USB_DEVICE_CONFIG_KEEP_ALIVE_MODE > 0U) &&             \
    defined(FSL_FEATURE_USB_KHCI_USB_RAM) && (FSL_FEATURE_USB_KHCI_USB_RAM > 0U)
                    s_waitForDataReceive = 1;
                    USB0->INTEN &= ~USB_INTEN_SOFTOKEN_MASK;
#endif
                }
            }
        }
        break;
        case kUSB_DeviceCdcEventSerialStateNotif:
            ((usb_device_cdc_acm_struct_t *)handle)->hasSentState = 0;
            error                                                 = kStatus_USB_Success;
            break;
        case kUSB_DeviceCdcEventSendEncapsulatedCommand:
            break;
        case kUSB_DeviceCdcEventGetEncapsulatedResponse:
            break;
        case kUSB_DeviceCdcEventSetCommFeature:
            if (USB_DEVICE_CDC_FEATURE_ABSTRACT_STATE == acmReqParam->setupValue)
            {
                if (1U == acmReqParam->isSetup)
                {
                    *(acmReqParam->buffer) = s_abstractState;
                    *(acmReqParam->length) = sizeof(s_abstractState);
                }
                else
                {
                    /* no action, data phase, s_abstractState has been assigned */
                }
                error = kStatus_USB_Success;
            }
            else if (USB_DEVICE_CDC_FEATURE_COUNTRY_SETTING == acmReqParam->setupValue)
            {
                if (1U == acmReqParam->isSetup)
                {
                    *(acmReqParam->buffer) = s_countryCode;
                    *(acmReqParam->length) = sizeof(s_countryCode);
                }
                else
                {
                    /* no action, data phase, s_countryCode has been assigned */
                }
                error = kStatus_USB_Success;
            }
            else
            {
                /* no action, return kStatus_USB_InvalidRequest */
            }
            break;
        case kUSB_DeviceCdcEventGetCommFeature:
            if (USB_DEVICE_CDC_FEATURE_ABSTRACT_STATE == acmReqParam->setupValue)
            {
                *(acmReqParam->buffer) = s_abstractState;
                *(acmReqParam->length) = COMM_FEATURE_DATA_SIZE;
                error                  = kStatus_USB_Success;
            }
            else if (USB_DEVICE_CDC_FEATURE_COUNTRY_SETTING == acmReqParam->setupValue)
            {
                *(acmReqParam->buffer) = s_countryCode;
                *(acmReqParam->length) = COMM_FEATURE_DATA_SIZE;
                error                  = kStatus_USB_Success;
            }
            else
            {
                /* no action, return kStatus_USB_InvalidRequest */
            }
            break;
        case kUSB_DeviceCdcEventClearCommFeature:
            break;
        case kUSB_DeviceCdcEventGetLineCoding:
            *(acmReqParam->buffer) = s_lineCoding;
            *(acmReqParam->length) = LINE_CODING_SIZE;
            error                  = kStatus_USB_Success;
            break;
        case kUSB_DeviceCdcEventSetLineCoding:
        {
            if (1U == acmReqParam->isSetup)
            {
                *(acmReqParam->buffer) = s_lineCoding;
                *(acmReqParam->length) = sizeof(s_lineCoding);
            }
            else
            {
                /* no action, data phase, s_lineCoding has been assigned */
            }
            error = kStatus_USB_Success;
        }
        break;
        case kUSB_DeviceCdcEventSetControlLineState:
        {
            s_usbCdcAcmInfo.dteStatus = acmReqParam->setupValue;
            /* activate/deactivate Tx carrier */
            if (acmInfo->dteStatus & USB_DEVICE_CDC_CONTROL_SIG_BITMAP_CARRIER_ACTIVATION)
            {
                acmInfo->uartState |= USB_DEVICE_CDC_UART_STATE_TX_CARRIER;
            }
            else
            {
                acmInfo->uartState &= (uint16_t)~USB_DEVICE_CDC_UART_STATE_TX_CARRIER;
            }

            /* activate carrier and DTE. Com port of terminal tool running on PC is open now */
            if (acmInfo->dteStatus & USB_DEVICE_CDC_CONTROL_SIG_BITMAP_DTE_PRESENCE)
            {
                acmInfo->uartState |= USB_DEVICE_CDC_UART_STATE_RX_CARRIER;
            }
            /* Com port of terminal tool running on PC is closed now */
            else
            {
                acmInfo->uartState &= (uint16_t)~USB_DEVICE_CDC_UART_STATE_RX_CARRIER;
            }

            /* Indicates to DCE if DTE is present or not */
            acmInfo->dtePresent = (acmInfo->dteStatus & USB_DEVICE_CDC_CONTROL_SIG_BITMAP_DTE_PRESENCE) ? true : false;

            /* Initialize the serial state buffer */
            acmInfo->serialStateBuf[0] = NOTIF_REQUEST_TYPE;                /* bmRequestType */
            acmInfo->serialStateBuf[1] = USB_DEVICE_CDC_NOTIF_SERIAL_STATE; /* bNotification */
            acmInfo->serialStateBuf[2] = 0x00;                              /* wValue */
            acmInfo->serialStateBuf[3] = 0x00;
            acmInfo->serialStateBuf[4] = 0x00; /* wIndex */
            acmInfo->serialStateBuf[5] = 0x00;
            acmInfo->serialStateBuf[6] = UART_BITMAP_SIZE; /* wLength */
            acmInfo->serialStateBuf[7] = 0x00;
            /* Notify to host the line state */
            acmInfo->serialStateBuf[4] = acmReqParam->interfaceIndex;
            /* Lower byte of UART BITMAP */
            uartBitmap    = (uint8_t *)&acmInfo->serialStateBuf[NOTIF_PACKET_SIZE + UART_BITMAP_SIZE - 2];
            uartBitmap[0] = acmInfo->uartState & 0xFFu;
            uartBitmap[1] = (acmInfo->uartState >> 8) & 0xFFu;
#if ((defined USB_DEVICE_CONFIG_CDC_CIC_EP_DISABLE) && (USB_DEVICE_CONFIG_CDC_CIC_EP_DISABLE > 0U))
#else
            len = (uint32_t)(NOTIF_PACKET_SIZE + UART_BITMAP_SIZE);
            if (0U == ((usb_device_cdc_acm_struct_t *)handle)->hasSentState)
            {
                error = USB_DeviceCdcAcmSend(handle, USB_CDC_VCOM_INTERRUPT_IN_ENDPOINT, acmInfo->serialStateBuf, len);
                if (kStatus_USB_Success != error)
                {
                    usb_echo("kUSB_DeviceCdcEventSetControlLineState error!");
                }
                ((usb_device_cdc_acm_struct_t *)handle)->hasSentState = 1;
            }
#endif
            /* Update status */
            if (acmInfo->dteStatus & USB_DEVICE_CDC_CONTROL_SIG_BITMAP_CARRIER_ACTIVATION)
            {
                /*  To do: CARRIER_ACTIVATED */
            }
            else
            {
                /* To do: CARRIER_DEACTIVATED */
            }

            if (1U == s_cdcVcom.attach)
            {
                s_cdcVcom.startTransactions = 1;
#if defined(FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED) && (FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED > 0U) && \
    defined(USB_DEVICE_CONFIG_KEEP_ALIVE_MODE) && (USB_DEVICE_CONFIG_KEEP_ALIVE_MODE > 0U) &&             \
    defined(FSL_FEATURE_USB_KHCI_USB_RAM) && (FSL_FEATURE_USB_KHCI_USB_RAM > 0U)
                s_waitForDataReceive = 1;
                USB0->INTEN &= ~USB_INTEN_SOFTOKEN_MASK;
                s_comOpen = 1;
                usb_echo("USB_APP_CDC_DTE_ACTIVATED\r\n");
#endif
            }
            error = kStatus_USB_Success;
        }
        break;
        case kUSB_DeviceCdcEventSendBreak:
            break;
        default:
            break;
    }

    return error;
}

/*!
 * @brief USB device callback function.
 *
 * This function handles the usb device specific requests.
 *
 * @param handle          The USB device handle.
 * @param event           The USB device event type.
 * @param param           The parameter of the device specific request.
 *
 * @return A USB error code or kStatus_USB_Success.
 */
usb_status_t USB_DeviceCallback(usb_device_handle handle, uint32_t event, void *param)
{
    usb_status_t error = kStatus_USB_InvalidRequest;
    uint16_t *temp16   = (uint16_t *)param;
    uint8_t *temp8     = (uint8_t *)param;

    switch (event)
    {
        case kUSB_DeviceEventBusReset:
        {
            s_cdcVcom.attach               = 0;
            s_cdcVcom.currentConfiguration = 0U;
            error                          = kStatus_USB_Success;
#if (defined(USB_DEVICE_CONFIG_EHCI) && (USB_DEVICE_CONFIG_EHCI > 0U)) || \
    (defined(USB_DEVICE_CONFIG_LPCIP3511HS) && (USB_DEVICE_CONFIG_LPCIP3511HS > 0U))
            /* Get USB speed to configure the device, including max packet size and interval of the endpoints. */
            if (kStatus_USB_Success == USB_DeviceClassGetSpeed(CONTROLLER_ID, &s_cdcVcom.speed))
            {
                USB_DeviceSetSpeed(handle, s_cdcVcom.speed);
            }
#endif
        }
        break;
        case kUSB_DeviceEventSetConfiguration:
            if (0U == (*temp8))
            {
                s_cdcVcom.attach               = 0;
                s_cdcVcom.currentConfiguration = 0U;
                error                          = kStatus_USB_Success;
            }
            else if (USB_CDC_VCOM_CONFIGURE_INDEX == (*temp8))
            {
                s_cdcVcom.attach               = 1;
                s_cdcVcom.currentConfiguration = *temp8;
                error                          = kStatus_USB_Success;
                /* Schedule buffer for receive */
                USB_DeviceCdcAcmRecv(s_cdcVcom.cdcAcmHandle, USB_CDC_VCOM_BULK_OUT_ENDPOINT, s_currRecvBuf,
                                     g_UsbDeviceCdcVcomDicEndpoints[1].maxPacketSize);
            }
            else
            {
                /* no action, return kStatus_USB_InvalidRequest */
            }
            break;
        case kUSB_DeviceEventSetInterface:
            if (0U != s_cdcVcom.attach)
            {
                uint8_t interface        = (uint8_t)((*temp16 & 0xFF00U) >> 0x08U);
                uint8_t alternateSetting = (uint8_t)(*temp16 & 0x00FFU);
                if (interface == USB_CDC_VCOM_COMM_INTERFACE_INDEX)
                {
                    if (alternateSetting < USB_CDC_VCOM_COMM_INTERFACE_ALTERNATE_COUNT)
                    {
                        s_cdcVcom.currentInterfaceAlternateSetting[interface] = alternateSetting;
                        error                                                 = kStatus_USB_Success;
                    }
                }
                else if (interface == USB_CDC_VCOM_DATA_INTERFACE_INDEX)
                {
                    if (alternateSetting < USB_CDC_VCOM_DATA_INTERFACE_ALTERNATE_COUNT)
                    {
                        s_cdcVcom.currentInterfaceAlternateSetting[interface] = alternateSetting;
                        error                                                 = kStatus_USB_Success;
                    }
                }
                else
                {
                    /* no action, return kStatus_USB_InvalidRequest */
                }
            }
            break;
        case kUSB_DeviceEventGetConfiguration:
            if (NULL != param)
            {
                /* Get current configuration request */
                *temp8 = s_cdcVcom.currentConfiguration;
                error  = kStatus_USB_Success;
            }
            break;
        case kUSB_DeviceEventGetInterface:
            if (NULL != param)
            {
                /* Get current alternate setting of the interface request */
                uint8_t interface = (uint8_t)((*temp16 & 0xFF00U) >> 0x08U);
                if (interface < USB_CDC_VCOM_INTERFACE_COUNT)
                {
                    *temp16 = (*temp16 & 0xFF00U) | s_cdcVcom.currentInterfaceAlternateSetting[interface];
                    error   = kStatus_USB_Success;
                }
            }
            break;
        case kUSB_DeviceEventGetDeviceDescriptor:
            if (NULL != param)
            {
                error = USB_DeviceGetDeviceDescriptor(handle, (usb_device_get_device_descriptor_struct_t *)param);
            }
            break;
        case kUSB_DeviceEventGetConfigurationDescriptor:
            if (NULL != param)
            {
                error = USB_DeviceGetConfigurationDescriptor(handle,
                                                             (usb_device_get_configuration_descriptor_struct_t *)param);
            }
            break;
        case kUSB_DeviceEventGetStringDescriptor:
            if (NULL != param)
            {
                /* Get device string descriptor request */
                error = USB_DeviceGetStringDescriptor(handle, (usb_device_get_string_descriptor_struct_t *)param);
            }
            break;
        default:
            /* no action, return kStatus_USB_InvalidRequest */
            break;
    }

    return error;
}

static void CDC_VCOM_BMEnterCritical(uint32_t *sr)
{
    *sr = DisableGlobalIRQ();
}

static void CDC_VCOM_BMExitCritical(uint32_t sr)
{
    EnableGlobalIRQ(sr);
}

/*!
 * @brief Application initialization function.
 *
 * This function initializes the application.
 *
 * @return None.
 */
void APPInit(void)
{
    USB_DeviceClockInit();
#if (defined(FSL_FEATURE_SOC_SYSMPU_COUNT) && (FSL_FEATURE_SOC_SYSMPU_COUNT > 0U))
    SYSMPU_Enable(SYSMPU, 0);
#endif /* FSL_FEATURE_SOC_SYSMPU_COUNT */

    s_cdcVcom.speed        = USB_SPEED_FULL;
    s_cdcVcom.attach       = 0;
    s_cdcVcom.cdcAcmHandle = (class_handle_t)NULL;
    s_cdcVcom.deviceHandle = NULL;

    if (kStatus_USB_Success != USB_DeviceClassInit(CONTROLLER_ID, &s_cdcAcmConfigList, &s_cdcVcom.deviceHandle))
    {
        usb_echo("USB device init failed\r\n");
    }
    else
    {
        usb_echo("USB device CDC virtual com demo\r\n");
        s_cdcVcom.cdcAcmHandle = s_cdcAcmConfigList.config->classHandle;
    }

    USB_DeviceIsrEnable();

    /*Add one delay here to make the DP pull down long enough to allow host to detect the previous disconnection.*/
    SDK_DelayAtLeastUs(5000, SDK_DEVICE_MAXIMUM_CPU_CLOCK_FREQUENCY);
    USB_DeviceRun(s_cdcVcom.deviceHandle);
}

/*!
 * @brief Application task function.
 *
 * This function runs the task for application.
 *
 * @return None.
 */
void APPTask(void)
{
    usb_status_t error = kStatus_USB_Error;
    uint32_t usbOsaCurrentSr;

    if ((1U == s_cdcVcom.attach) && (1U == s_cdcVcom.startTransactions))
    {
        /* Enter critical can not be added here because of the loop */
        /* endpoint callback length is USB_CANCELLED_TRANSFER_LENGTH (0xFFFFFFFFU) when transfer is canceled */
        if ((0 != s_recvSize) && (USB_CANCELLED_TRANSFER_LENGTH != s_recvSize))
        {
            /* The operating timing sequence has guaranteed there is no conflict to access the s_recvSize between USB
               ISR and this task. Therefore, the following code of Enter/Exit ctitical mode is useless,
               only to mention users the exclusive access of s_recvSize if users implement their own
               application referred to this SDK demo */
            CDC_VCOM_BMEnterCritical(&usbOsaCurrentSr);
            if ((0U != s_recvSize) && (USB_CANCELLED_TRANSFER_LENGTH != s_recvSize))
            {
                /* Copy Buffer to Send Buff */
//                memcpy(s_currSendBuf, s_currRecvBuf, s_recvSize);
                memcpy(receivedInput, s_currRecvBuf, s_recvSize);
                s_sendSize = s_recvSize;
                s_recvSize = 0;
//                if(s_currRecvBuf[0] == 'a')
//                {
//                	bypassflag = 1;
////                	CommSelection = 7;
//					if(0 == GPIO_PinRead(GPIO2, 22))
//					{
//						GPIO_PinWrite(GPIO2, 22U, 1U);
////						SDK_DelayAtLeastUs(3000000, CLOCK_GetFreq(kCLOCK_CpuClk));
//					}
//                }
//                else if(s_currRecvBuf[0] == 'b')
//                {
//                	bypassflag = 0;
////    				ID[0][0] = 0x06080781;	//PTP message ID
////    				ID[1][0] = 0x06080f81;	//PTP message ID
////                	CommSelection = 3;
//                }
                displayInput();
            }
            CDC_VCOM_BMExitCritical(usbOsaCurrentSr);
        }

//        if (0U != s_sendSize)
//        {
//            uint32_t size = s_sendSize;
//            s_sendSize    = 0;
//
//            error = USB_DeviceCdcAcmSend(s_cdcVcom.cdcAcmHandle, USB_CDC_VCOM_BULK_IN_ENDPOINT, s_currSendBuf, size);
//
//            if (error != kStatus_USB_Success)
//            {
//                /* Failure to send Data Handling code here */
//            }
//        }
#if defined(FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED) && (FSL_FEATURE_USB_KHCI_KEEP_ALIVE_ENABLED > 0U) && \
    defined(USB_DEVICE_CONFIG_KEEP_ALIVE_MODE) && (USB_DEVICE_CONFIG_KEEP_ALIVE_MODE > 0U) &&             \
    defined(FSL_FEATURE_USB_KHCI_USB_RAM) && (FSL_FEATURE_USB_KHCI_USB_RAM > 0U)
        if ((s_waitForDataReceive))
        {
            if (s_comOpen == 1)
            {
                /* Wait for all the packets been sent during opening the com port. Otherwise these packets may
                 * wake up the system.
                 */
                usb_echo("Waiting to enter lowpower ...\r\n");
                for (uint32_t i = 0U; i < 16000000U; ++i)
                {
                    __NOP(); /* delay */
                }

                s_comOpen = 0;
            }
            usb_echo("Enter lowpower\r\n");
            BOARD_DbgConsole_Deinit();
            USB0->INTEN &= ~USB_INTEN_TOKDNEEN_MASK;
            USB_EnterLowpowerMode();

            s_waitForDataReceive = 0;
            USB0->INTEN |= USB_INTEN_TOKDNEEN_MASK;
            BOARD_DbgConsole_Init();
            usb_echo("Exit  lowpower\r\n");
        }
#endif
    }
}

void displayInput()
{
    usb_status_t error = kStatus_USB_Error;
    if (0U != s_sendSize)
    {
        uint32_t size = s_sendSize;
        s_sendSize    = 0;

        error = USB_DeviceCdcAcmSend(s_cdcVcom.cdcAcmHandle, USB_CDC_VCOM_BULK_IN_ENDPOINT, &lastreceivedInput, size);

        if (error != kStatus_USB_Success)
        {
            /* Failure to send Data Handling code here */
        }
    }
}

void inputOperations()
{
	switch((int)lastreceivedInput){
		case 'a':
			if(!onetimeinputdetection[0])
			{
//				bypassflag = 1;
				teraterm_control_enabled = true;
				displayInput();
				onetimeinputdetection[0] = 1;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//ENABLE BYPASS COMMAND
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'e':
			if(!onetimeinputdetection[1])
			{
				if(!GPIO_PinRead(GPIO2, 22))
				{
					if(moduleType == Tonhe)
					{
	//					module_start_stop_broadcast.module_start_stop = stop;
						module_start_stop_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
							module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_start_stop = stop;
//						for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						{
//							start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//						}
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
					}
					else
					{
	//					maxwell_parameter_broadcast.setboot = SHUTDOWN;
						if(moduleType == Maxwell)
						{
						for(uint8_t j = 1; j<=MODULE_MAX_ADDRESS; j++)
						{
//							maxwell_parameter[j-1].setboot = SHUTDOWN;
							bootMaxwell[j-1] = SHUTDOWN;
						}
						}
						else
						{
							for(uint8_t j = 1; j<=no_of_guns; j++)
							{
	//							maxwell_parameter[j-1].setboot = SHUTDOWN;
								maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
							}
						}
					}
					GPIO_PinWrite(GPIO2, 22, 1);
//					SDK_DelayAtLeastUs(3000000, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 1;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//AC CONTACTOR ON
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'E':
			if(!onetimeinputdetection[19])
			{
				if(GPIO_PinRead(GPIO2, 22))
				{
					if(moduleType == Tonhe)
					{
	//					module_start_stop_broadcast.module_start_stop = stop;
						module_start_stop_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
							module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_start_stop = stop;
//						for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						{
//							start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//						}
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
					}
					else
					{
	//					maxwell_parameter_broadcast.setboot = SHUTDOWN;
						if(moduleType == Maxwell)
						{
						for(uint8_t j = 1; j<=MODULE_MAX_ADDRESS; j++)
						{
//							maxwell_parameter[j-1].setboot = SHUTDOWN;
							bootMaxwell[j-1] = SHUTDOWN;
						}
						}
						else
						{
							for(uint8_t j = 1; j<=no_of_guns; j++)
							{
	//							maxwell_parameter[j-1].setboot = SHUTDOWN;
								maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
							}
						}
					}
					GPIO_PinWrite(GPIO2, 22, 0);
//					SDK_DelayAtLeastUs(3000000, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 1;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//AC CONTACTOR OFF
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'f':
			if(!onetimeinputdetection[2])
			{
//				if(!GPIO_PinRead(GPIO2, 19))
//					GPIO_PinWrite(GPIO2, 19, 1);
//				else
//				{
//					GPIO_PinWrite(GPIO2, 19, 0);
////					display("\n\rF40",5);
//				}
//				if(!GPIO_PinRead(GPIO2, 24))
//					GPIO_PinWrite(GPIO2, 24, 1);
//				else
//					GPIO_PinWrite(GPIO2, 24, 0);
//				if(!GPIO_PinRead(GPIO2, 30U))
//					GPIO_PinWrite(GPIO2, 30U, 1);
//				else
//					GPIO_PinWrite(GPIO2, 30U, 0);
//				if(!GPIO_PinRead(GPIO2, 27U))
//					GPIO_PinWrite(GPIO2, 27U, 1);
//				else
//					GPIO_PinWrite(GPIO2, 27U, 0);
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 1;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//DC1 CONTACTOR ON/OFF
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'F':
			if(!onetimeinputdetection[20])
			{
				set_output_voltage_broadcast = 1;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 1;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'g':
			if(!onetimeinputdetection[3])
			{
				if(!GPIO_PinRead(GPIO2, 19))
					GPIO_PinWrite(GPIO2, 19, 1);
				else
				{
					GPIO_PinWrite(GPIO2, 19, 0);
//					display("\n\rF40",5);
				}
				if(!GPIO_PinRead(GPIO2, 20))
					GPIO_PinWrite(GPIO2, 20, 1);
				else
				{
					GPIO_PinWrite(GPIO2, 20, 0);
//					display("\n\rF41",5);
				}
				if(!GPIO_PinRead(GPIO2, 21))
					GPIO_PinWrite(GPIO2, 21, 1);
				else
					GPIO_PinWrite(GPIO2, 21, 0);
//				if(!GPIO_PinRead(GPIO2, 26))
//					GPIO_PinWrite(GPIO2, 26, 1);
//				else
//					GPIO_PinWrite(GPIO2, 26, 0);
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 1;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//DC COMMON CONTACTOR ON/OFF
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'G':
			if(!onetimeinputdetection[21])
			{
				set_output_voltage_broadcast = 0;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 1;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'h':
			if(!onetimeinputdetection[4])
			{
//				if(!GPIO_PinRead(GPIO2, 21))
//					GPIO_PinWrite(GPIO2, 21, 1);
//				else
//					GPIO_PinWrite(GPIO2, 21, 0);
//				if(!GPIO_PinRead(GPIO2, 28U))
//					GPIO_PinWrite(GPIO2, 28U, 1);
//				else
//					GPIO_PinWrite(GPIO2, 28U, 0);
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 1;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//DC2 CONTACTOR ON/OFF
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'H':
			if(!onetimeinputdetection[22])
			{
				gun_command = 1;
				if(firsttimefault == 1 && (chargeinfo.ControlPilotState == 1 || chargeinfo.ControlPilotState == 2 || chargeinfo.ControlPilotState == 3) && !plug_n_play)
				{
					if(gunstatus == 0 && gun_command == 1 && gunselection == 1)
					{
						if(evsedcstatus.EVSEStatusCode == 0x0c)
						{
							evsedcstatus.EVSEStatusCode = 0x01;
							charging_flag[0] = 1;
						}
					}
				}
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 1;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 't':
			if(!onetimeinputdetection[23])
			{
				gun_command = 3;
				if((gunstatus == 0 || gunstatus == 1 || gunstatus == 2) && gun_command == 3 && gunselection == 1 && !plug_n_play)
				{
					if(evsedcstatus.EVSEStatusCode == 0x01)
						evsedcstatus.EVSEStatusCode = 0x02;
					display("\n\rstop other cond 5 ...\n\r", 25);
				}
//				ID[0][0] = 0x0607ff80;	//Broadcast message ID
//				ID[1][0] = 0x0607ff80;	//Broadcast message ID
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 1;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//Module Group no. update
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'j':
			if(!onetimeinputdetection[5])
			{
				boot[0] = 0x00000000;
				if(moduleType == Tonhe)
				{
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_start_stop = start;
//					module_start_stop_broadcast.module_start_stop = start;
					//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//					{
					//							start_stop_over_undervoltage_Sett[j-1].module_start_stop = start;
					//					}
//										start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//										if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//											messageType = PTP;
									}
									else
									{
					//					maxwell_parameter_broadcast.setboot = BOOTON;
					//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//					{
					////							maxwell_parameter[j-1].setboot = BOOTON;
					//							bootMaxwell[j-1] = BOOTON;
					//					}
										if(moduleType == Maxwell)
											bootMaxwell[0] = BOOTON;
										else
											maxwell_parameter_intragroup_broadcast[0].setboot = BOOTON;
				}
//				CommSelection = 0;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 1;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//RECTIFIER1 ON
			}
//			CommSelection = 0;
			break;
		case 'k':
			if(!onetimeinputdetection[6])
			{
				boot[0] = 0x00010000;
				if(moduleType == Tonhe)
				{
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_start_stop = stop;
//					module_start_stop_broadcast.module_start_stop = stop;
					//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//					{
					//						start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
					//					}
//										start_stop_over_undervoltage_Sett[0].module_start_stop = stop;
//										if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//											messageType = PTP;
									}
									else
									{
					//					maxwell_parameter_broadcast.setboot = SHUTDOWN;
					//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//					{
					////						maxwell_parameter[j-1].setboot = SHUTDOWN;
					//						bootMaxwell[j-1] = SHUTDOWN;
					//					}
										if(moduleType == Maxwell)
											bootMaxwell[0] = SHUTDOWN;
										else
											maxwell_parameter_intragroup_broadcast[0].setboot = SHUTDOWN;
				}
//				CommSelection = 0;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 1;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//RECTIFIER1 OFF
			}
//			CommSelection = 0;
			break;
		case 'l':
			if(!onetimeinputdetection[7])
			{
				boot[1] = 0x00000000;
				if(moduleType == Tonhe)
				{
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_start_stop = start;
//					module_start_stop_broadcast.module_start_stop = start;
//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					{
//							start_stop_over_undervoltage_Sett[j-1].module_start_stop = start;
//					}
//					start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
				}
				else
				{
//					maxwell_parameter_broadcast.setboot = BOOTON;
//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					{
////							maxwell_parameter[j-1].setboot = BOOTON;
//							bootMaxwell[j-1] = BOOTON;
//					}
					if(moduleType == Maxwell)
						bootMaxwell[1] = BOOTON;
					else
						maxwell_parameter_intragroup_broadcast[1].setboot = BOOTON;
				}
//				CommSelection = 0;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 1;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
				//RECTIFIER2 ON
			}
//			CommSelection = 0;
			break;
		case 'm':
			if(!onetimeinputdetection[8])
			{
				boot[1] = 0x00010000;
				if(moduleType == Tonhe)
				{
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_start_stop = stop;
//					module_start_stop_broadcast.module_start_stop = stop;
//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					{
//						start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//					}
//					start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
				}
				else
				{
//					maxwell_parameter_broadcast.setboot = SHUTDOWN;
//					for(uint8_t j = PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					{
////						maxwell_parameter[j-1].setboot = SHUTDOWN;
//						bootMaxwell[j-1] = SHUTDOWN;
//					}
					if(moduleType == Maxwell)
						bootMaxwell[1] = SHUTDOWN;
					else
						maxwell_parameter_intragroup_broadcast[1].setboot = SHUTDOWN;
				}
//				CommSelection = 0;
				//RECTIFIER2 OFF
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 1;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			CommSelection = 0;
			break;
		case 'v':
			if(!onetimeinputdetection[9])
			{
				//SET VOLTAGE COMMAND
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 1;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'w':
			if(!onetimeinputdetection[24])
			{
				//SET VOLTAGE COMMAND
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 1;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'i':
			if(!onetimeinputdetection[10])
			{
				//SET CURRENT COMMAND
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 1;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'x':
			if(!onetimeinputdetection[25])
			{
				//SET CURRENT COMMAND
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 1;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'o':
			if(!onetimeinputdetection[11])
			{
				//GUN1 OCPP CHARGING CONTROL ENABLE COMMAND
				input_mode_configuration.input_mode_config = AC_input_source;
				messageType = BROADCAST;
				INPUT_MODE_CONFIGURATION_BROADCAST_FLAG = 0;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 1;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'p':
			if(!onetimeinputdetection[12])
			{
				//GUN1 OCPP CHARGING CONTROL DISABLE COMMAND
				input_mode_configuration.input_mode_config = DC_input_source;
				messageType = BROADCAST;
				INPUT_MODE_CONFIGURATION_BROADCAST_FLAG = 0;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 1;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'q':
			if(!onetimeinputdetection[13])
			{
				gun_command2 = 1;
				if(firsttimefault2 == 1 && (chargeinfo_1.ControlPilotState_1 == 1 || chargeinfo_1.ControlPilotState_1 == 2 || chargeinfo_1.ControlPilotState_1 == 3) && !plug_n_play2)
				{
					if(gunstatus2 == 0 && gun_command2 == 1 && gunselection == 2)
					{
						if(evsedcstatus_1.EVSEStatusCode_1 == 0x0c)
						{
							evsedcstatus_1.EVSEStatusCode_1 = 0x01;
							charging_flag[1] = 1;
							display("\n\rvirtual comm...\n\r", 19);
						}
					}
				}
				//GUN2 OCPP CHARGING CONTROL ENABLE COMMAND
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 1;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'r':
			if(!onetimeinputdetection[14])
			{
				gun_command2 = 3;
				if((gunstatus2 == 0 || gunstatus2 == 1 || gunstatus2 == 2) && gun_command2 == 3 && gunselection == 2 && !plug_n_play2)
				{
					if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
						evsedcstatus_1.EVSEStatusCode_1 = 0x02;
				}
				//GUN2 OCPP CHARGING CONTROL DISABLE COMMAND
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 1;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 's':
			if(!onetimeinputdetection[15])
			{
				//CONNECTIVITY AND CODE VERSION COMMAND
								if(!GPIO_PinRead(GPIO2, 24))
									GPIO_PinWrite(GPIO2, 24, 1);
								else
									GPIO_PinWrite(GPIO2, 24, 0);
								if(!GPIO_PinRead(GPIO2, 30U))
									GPIO_PinWrite(GPIO2, 30U, 1);
								else
									GPIO_PinWrite(GPIO2, 30U, 0);
//								if(!GPIO_PinRead(GPIO2, 27U))
//									GPIO_PinWrite(GPIO2, 27U, 1);
//								else
//									GPIO_PinWrite(GPIO2, 27U, 0);
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 1;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'b':
			if(!onetimeinputdetection[16])
			{
				//DISABLE BYPASS COMMAND
//				bypassflag = 0;
				teraterm_control_enabled = false;
				displayInput();
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 1;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'V':
			if(!onetimeinputdetection[17])
			{
				voltageInput = voltageInputdigit[0] * 100 + voltageInputdigit[1] * 10 + voltageInputdigit[2];
				if(moduleType == Tonhe)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_parameter_setting_broadcast.charging_voltage = (float)voltageInput;
//					module_parameter_setting_broadcast.charging_voltage = (float)voltageInput;
					//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//						start_stop_over_undervoltage_Sett[j-1].charging_voltage = (float)voltageInput;
//										if(messageType == PTP && INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//											start_stop_over_undervoltage_Sett[0].charging_voltage = (float)voltageInput;
//										else
//											module_parameter_setting_broadcast.charging_voltage = (float)voltageInput;
									}
									else
									{
										if(moduleType == Maxwell)
										{
										if(set_output_voltage_broadcast)
											maxwell_parameter_broadcast.setoutputvoltage = (float)voltageInput;
										else
										{
					//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//						maxwell_parameter[j-1].setoutputvoltage = (float)voltageInput;
										maxwell_parameter[0].setoutputvoltage = (float)voltageInput;
										}
										}
										else
										{
											maxwell_parameter_intragroup_broadcast[0].setoutputvoltage = (float)voltageInput;
										}
				}
				setoutputvoltage1 = (float)voltageInput;
				setoutputvoltage2 = (float)voltageInput;
				setoutputvoltage = (float)voltageInput;
//				CommSelection = 0;
				//VOLTAGE SET OPERATION COMPLETED HERE
//				displaydecimaldata16bit(&voltageInput, 1);
				displaydecimaldata8bit(&voltageInputdigit, 3);
				displayInput();
				voltageInput = 0;
				for(int j=0; j<3; j++)
					voltageInputdigit[j] = 0;
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 1;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'A':
			if(!onetimeinputdetection[18])
			{
				currentInput = currentInputdigit[0] * 100 + currentInputdigit[1] * 10 + currentInputdigit[2] * 1;
				if(moduleType == Tonhe)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_parameter_setting_broadcast.charging_current = (float)currentInput / NO_OF_MODULES_PER_GUN;
//					module_parameter_setting_broadcast.charging_current = (float)currentInput / MODULE_MAX_ADDRESS;
					//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//						start_stop_over_undervoltage_Sett[j-1].charging_current = (float)currentInput / MODULE_MAX_ADDRESS;
//										start_stop_over_undervoltage_Sett[0].charging_current = (float)currentInput / MODULE_MAX_ADDRESS;
//										if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//											messageType = PTP;
									}
									else
									{
					//					maxwell_parameter_broadcast.setcurrentlimit = (float)currentInput / (30 * MODULE_MAX_ADDRESS);
					//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
					//						maxwell_parameter[j-1].setcurrentlimit = (float)currentInput / (30 * MODULE_MAX_ADDRESS);
										if(moduleType == Maxwell)
											maxwell_parameter[0].setcurrentlimit = (float)currentInput / (30 * NO_OF_MODULES_PER_GUN);
										else
											maxwell_parameter_intragroup_broadcast[0].setcurrentlimit = (float)currentInput / (30 * NO_OF_MODULES_PER_GUN);
				}
				setoutputcurrent[0] = (float)currentInput;
				setoutputcurrent[1] = (float)currentInput;
//				CommSelection = 0;
				//CURRENT SET OPERATION COMPLETED HERE
//				displaydecimaldata16bit(&currentInput, 1);
				displaydecimaldata8bit(&currentInputdigit, 3);
				displayInput();
				currentInput = 0;
				for(int j=0; j<3; j++)
					currentInputdigit[j] = 0;
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 1;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'W':
			if(!onetimeinputdetection[26])
			{
				voltageInput = voltageInputdigit[0] * 100 + voltageInputdigit[1] * 10 + voltageInputdigit[2];
				if(moduleType == Tonhe)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_parameter_setting_broadcast.charging_voltage = (float)voltageInput;
//					module_parameter_setting_broadcast.charging_voltage = (float)voltageInput;
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[j-1].charging_voltage = (float)voltageInput;
//					if(messageType == PTP && INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						start_stop_over_undervoltage_Sett[1].charging_voltage = (float)voltageInput;
//					else
//						module_parameter_setting_broadcast.charging_voltage = (float)voltageInput;
				}
				else
				{
					if(moduleType == Maxwell)
					{
					if(set_output_voltage_broadcast)
						maxwell_parameter_broadcast.setoutputvoltage = (float)voltageInput;
					else
					{
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						maxwell_parameter[j-1].setoutputvoltage = (float)voltageInput;
					maxwell_parameter[1].setoutputvoltage = (float)voltageInput;
					}
					}
					else
					{
						maxwell_parameter_intragroup_broadcast[1].setoutputvoltage = (float)voltageInput;
					}
				}
				setoutputvoltage1 = (float)voltageInput;
				setoutputvoltage2 = (float)voltageInput;
				setoutputvoltage = (float)voltageInput;
//				CommSelection = 0;
				//VOLTAGE SET OPERATION COMPLETED HERE
//				displaydecimaldata16bit(&voltageInput, 1);
				displaydecimaldata8bit(&voltageInputdigit, 3);
				displayInput();
				voltageInput = 0;
				for(int j=0; j<3; j++)
					voltageInputdigit[j] = 0;
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 1;onetimeinputdetection[27] = 0;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		case 'X':
			if(!onetimeinputdetection[27])
			{
				currentInput = currentInputdigit[0] * 100 + currentInputdigit[1] * 10 + currentInputdigit[2] * 1;
				if(moduleType == Tonhe)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_parameter_setting_broadcast.charging_current = (float)currentInput / NO_OF_MODULES_PER_GUN;
//					module_parameter_setting_broadcast.charging_current = (float)currentInput / MODULE_MAX_ADDRESS;
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[j-1].charging_current = (float)currentInput / MODULE_MAX_ADDRESS;
//					start_stop_over_undervoltage_Sett[1].charging_current = (float)currentInput / MODULE_MAX_ADDRESS;
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
				}
				else
				{
//					maxwell_parameter_broadcast.setcurrentlimit = (float)currentInput / (30 * MODULE_MAX_ADDRESS);
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						maxwell_parameter[j-1].setcurrentlimit = (float)currentInput / (30 * MODULE_MAX_ADDRESS);
					if(moduleType == Maxwell)
						maxwell_parameter[1].setcurrentlimit = (float)currentInput / (30 * NO_OF_MODULES_PER_GUN);
					else
						maxwell_parameter_intragroup_broadcast[1].setcurrentlimit = (float)currentInput / (30 * NO_OF_MODULES_PER_GUN);
				}
				setoutputcurrent[0] = (float)currentInput;
				setoutputcurrent[1] = (float)currentInput;
//				CommSelection = 0;
				//CURRENT SET OPERATION COMPLETED HERE
//				displaydecimaldata16bit(&currentInput, 1);
				displaydecimaldata8bit(&currentInputdigit, 3);
				displayInput();
				currentInput = 0;
				for(int j=0; j<3; j++)
					currentInputdigit[j] = 0;
				onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
				onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
				onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
				onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
				onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
				onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
				onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 1;
			}
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
		default:
			onetimeinputdetection[0] = 0;onetimeinputdetection[1] = 0;onetimeinputdetection[2] = 0;onetimeinputdetection[3] = 0;
			onetimeinputdetection[4] = 0;onetimeinputdetection[5] = 0;onetimeinputdetection[6] = 0;onetimeinputdetection[7] = 0;
			onetimeinputdetection[8] = 0;onetimeinputdetection[9] = 0;onetimeinputdetection[10] = 0;onetimeinputdetection[11] = 0;
			onetimeinputdetection[12] = 0;onetimeinputdetection[13] = 0;onetimeinputdetection[14] = 0;onetimeinputdetection[15] = 0;
			onetimeinputdetection[16] = 0;onetimeinputdetection[17] = 0;onetimeinputdetection[18] = 0;onetimeinputdetection[19] = 0;
			onetimeinputdetection[20] = 0;onetimeinputdetection[21] = 0;onetimeinputdetection[22] = 0;onetimeinputdetection[23] = 0;
			onetimeinputdetection[24] = 0;onetimeinputdetection[25] = 0;onetimeinputdetection[26] = 0;onetimeinputdetection[27] = 0;
//			if(boot[0]==0x00000000 || boot[1] == 0x00000000)
//				CommSelection = 0;
			break;
	}
	if(lastreceivedInput!='v' && lastreceivedInput!='i')
	{
		lastreceivedInput = receivedInput[0];
		receivedInput[0] = 0;
	}
	else
	{
		if(lastreceivedInput == 'v')
		{
//			static uint8_t voltageInputdigit[3];
			static int8_t voltageInputcounter = 2;
			if(receivedInput[0] >= 48 && receivedInput[0] <= 57 && voltageInputcounter != -1)
			{
//				voltageInput += (receivedInput[0] - 48)*((uint16_t)pow(10,voltageInputcounter));
				voltageInputdigit[2 - voltageInputcounter] = receivedInput[0] - 48;
				voltageInputcounter--;
				receivedInput[0] = 0;
//				if(voltageInputcounter==-1)
//					voltageInputcounter = 2;
			}
			else if(receivedInput[0] == 'V' || receivedInput[0] == 'W')
			{
				lastreceivedInput = receivedInput[0];
				receivedInput[0] = 0;
				voltageInputcounter = 2;
			}
		}
		else if(lastreceivedInput == 'i')
		{
			static int8_t currentInputcounter = 2;
			if(receivedInput[0] >= 48 && receivedInput[0] <= 57 && currentInputcounter != -1)
			{
//				currentInput += (receivedInput[0] - 48)*((uint16_t)pow(10,currentInputcounter));
				currentInputdigit[2-currentInputcounter] = receivedInput[0] - 48;
				currentInputcounter--;
				receivedInput[0] = 0;
//				if(currentInputcounter>=3)
//					currentInputcounter = 0;
			}
			else if(receivedInput[0] == 'A' || receivedInput[0] == 'X')
			{
				lastreceivedInput = receivedInput[0];
				receivedInput[0] = 0;
				currentInputcounter = 2;
			}
		}
	}
}

uint8_t intToAscii(char character)
{
	return '0' + character;
}

void display(const uint8_t* data, uint8_t length)
{
    usb_status_t error = kStatus_USB_Error;
    if ((1U == s_cdcVcom.attach) && (1U == s_cdcVcom.startTransactions))
    {
        SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
    if (0U != length)
    {
    	for(int i=0; i<length; i++)
    	{
    		if(data[i]>=0 && data[i]<=9)
    			s_currSendBuf[i] = (uint8_t)intToAscii(data[i]);
    		else
    			s_currSendBuf[i] = (uint8_t)data[i];
    	}
        uint32_t size = length;
        length    = 0;

        error = USB_DeviceCdcAcmSend(s_cdcVcom.cdcAcmHandle, USB_CDC_VCOM_BULK_IN_ENDPOINT, s_currSendBuf, size);

        if (error != kStatus_USB_Success)
        {
            /* Failure to send Data Handling code here */
        	for(int i=0; i<size; i++)
        	{
        		s_currSendBuf[i] = 0;
        	}
        }
        else
        {
        	for(int i=0; i<size; i++)
        	{
        		s_currSendBuf[i] = 0;
        	}
        }
    }
    SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
    }
}

void displaydecimaldata64bit(uint64_t* data, uint8_t length)
{
	for(uint8_t j=0; j<length; j++)
	{
		uint8_t tempDisplay[10]={0};
		uint8_t tempswapDisplay[10]={0};
		uint8_t size = 1, i = 0;
		uint64_t tempNum = data[j];
		do
		{
			tempDisplay[i] = (uint8_t)(tempNum % 10); 	//iter1:- i=0, tempNum=132, tempDisplay[0]=2	iter2:- i=1, tempNum=13, tempDisplay[1]=3		iter3:- i=2, tempNum=1, tempDisplay[2]=1
			tempNum = tempNum / 10;						//iter1:- i=0, tempNum=13, 						iter2:- i=1, tempNum=1,							iter3:- i=2, tempNum=0,
			if(tempNum != 0)							//iter1:- (tempNum!=0) => true,					iter2:- (tempNum!=0) => true,					iter3:- (tempNum!=0) => false,
			{
				i++;									//iter1:- i=1,									iter2:- i=2,
				size++;									//iter1:- size=2,								iter2:- size=3,
			}
		}
		while(tempNum > 0);								//iter1:- (tempNum>0) => true,					iter2:- (tempNum>0) => true,					iter3:- (tempNum>0) => false,
		for(uint8_t i=0; i<size; i++)
			tempswapDisplay[i] = tempDisplay[size-i-1];
		display(&tempswapDisplay[0], size);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display(",", 1);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	}
}

void displaydecimaldata32bit(uint32_t* data, uint8_t length)
{
	for(uint8_t j=0; j<length; j++)
	{
		uint8_t tempDisplay[10]={0};
		uint8_t tempswapDisplay[10]={0};
		uint8_t size = 1, i = 0;
		uint32_t tempNum = data[j];
		do
		{
			tempDisplay[i] = (uint8_t)(tempNum % 10); 	//iter1:- i=0, tempNum=132, tempDisplay[0]=2	iter2:- i=1, tempNum=13, tempDisplay[1]=3		iter3:- i=2, tempNum=1, tempDisplay[2]=1
			tempNum = tempNum / 10;						//iter1:- i=0, tempNum=13, 						iter2:- i=1, tempNum=1,							iter3:- i=2, tempNum=0,
			if(tempNum != 0)							//iter1:- (tempNum!=0) => true,					iter2:- (tempNum!=0) => true,					iter3:- (tempNum!=0) => false,
			{
				i++;									//iter1:- i=1,									iter2:- i=2,
				size++;									//iter1:- size=2,								iter2:- size=3,
			}
		}
		while(tempNum > 0);								//iter1:- (tempNum>0) => true,					iter2:- (tempNum>0) => true,					iter3:- (tempNum>0) => false,
		for(uint8_t i=0; i<size; i++)
			tempswapDisplay[i] = tempDisplay[size-i-1];
		display(&tempswapDisplay[0], size);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display(",", 1);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	}
}

void displaydecimaldata16bit(uint16_t* data, uint8_t length)
{
	for(uint8_t j=0; j<length; j++)
	{
		uint8_t tempDisplay[10]={0};
		uint8_t tempswapDisplay[10]={0};
		uint8_t size = 1, i = 0;
		uint16_t tempNum = data[j];
		do
		{
			tempDisplay[i] = (uint8_t)(tempNum % 10); 	//iter1:- i=0, tempNum=132, tempDisplay[0]=2	iter2:- i=1, tempNum=13, tempDisplay[1]=3		iter3:- i=2, tempNum=1, tempDisplay[2]=1
			tempNum = tempNum / 10;						//iter1:- i=0, tempNum=13, 						iter2:- i=1, tempNum=1,							iter3:- i=2, tempNum=0,
			if(tempNum != 0)							//iter1:- (tempNum!=0) => true,					iter2:- (tempNum!=0) => true,					iter3:- (tempNum!=0) => false,
			{
				i++;									//iter1:- i=1,									iter2:- i=2,
				size++;									//iter1:- size=2,								iter2:- size=3,
			}
		}
		while(tempNum > 0);								//iter1:- (tempNum>0) => true,					iter2:- (tempNum>0) => true,					iter3:- (tempNum>0) => false,
		for(uint8_t i=0; i<size; i++)
			tempswapDisplay[i] = tempDisplay[size-i-1];
		display(&tempswapDisplay[0], size);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display(",", 1);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	}
}

void displaydecimaldata8bit(uint8_t* data, uint8_t length)
{
	for(uint8_t j=0; j<length; j++)
	{
		uint8_t tempDisplay[10]={0};
		uint8_t tempswapDisplay[10]={0};
		uint8_t size = 1, i = 0;
		uint8_t tempNum = data[j];
		do
		{
			tempDisplay[i] = (uint8_t)(tempNum % 10); 	//iter1:- i=0, tempNum=132, tempDisplay[0]=2	iter2:- i=1, tempNum=13, tempDisplay[1]=3		iter3:- i=2, tempNum=1, tempDisplay[2]=1
			tempNum = tempNum / 10;						//iter1:- i=0, tempNum=13, 						iter2:- i=1, tempNum=1,							iter3:- i=2, tempNum=0,
			if(tempNum != 0)							//iter1:- (tempNum!=0) => true,					iter2:- (tempNum!=0) => true,					iter3:- (tempNum!=0) => false,
			{
				i++;									//iter1:- i=1,									iter2:- i=2,
				size++;									//iter1:- size=2,								iter2:- size=3,
			}
		}
		while(tempNum > 0);								//iter1:- (tempNum>0) => true,					iter2:- (tempNum>0) => true,					iter3:- (tempNum>0) => false,
		for(uint8_t i=0; i<size; i++)
			tempswapDisplay[i] = tempDisplay[size-i-1];
		display(&tempswapDisplay[0], size);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display(",", 1);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	}
}
