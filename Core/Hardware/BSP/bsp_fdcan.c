#include "bsp_fdcan.h"

void can_filter_init(void)
{
	FDCAN_FilterTypeDef fdcan_filter;

	fdcan_filter.IdType = FDCAN_EXTENDED_ID;
	fdcan_filter.FilterIndex = 0;
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	fdcan_filter.FilterID1 = 0x00000000U;
	fdcan_filter.FilterID2 = 0x00000000U;
	HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter);

	fdcan_filter.IdType = FDCAN_STANDARD_ID;                      
	fdcan_filter.FilterIndex = 0;                                
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;         
	fdcan_filter.FilterID1 = 0x00;
	fdcan_filter.FilterID2 = 0x00;
	HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter);

	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_TX_COMPLETE, FDCAN_TX_BUFFER0);
}


void bsp_can_init(void)
{
	can_filter_init();
	HAL_FDCAN_Start(&hfdcan1);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ActivateNotification(&hfdcan1,0 | FDCAN_IT_TX_COMPLETE | FDCAN_IT_TX_FIFO_EMPTY | FDCAN_IT_BUS_OFF
                                           | FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR
                                           | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING,0x00000F00);
}


void bsp_can2_init(void)
{
	if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2,FDCAN_ACCEPT_IN_RX_FIFO0,FDCAN_ACCEPT_IN_RX_FIFO0,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
	{
		Error_Handler();
	}

	if (HAL_FDCAN_ActivateNotification(&hfdcan2,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0) != HAL_OK)
	{
		Error_Handler();
	}
}


static uint8_t fdcanx_send_frame(hcan_t *hfdcan, uint32_t id, uint8_t *data,uint32_t len, uint32_t id_type)
{
    FDCAN_TxHeaderTypeDef pTxHeader = {0};
    uint8_t is_fd;

    if (hfdcan == NULL || (data == NULL && len > 0u))
        return 1u;

    if ((id_type == FDCAN_STANDARD_ID && id > 0x7FFu) ||
        (id_type == FDCAN_EXTENDED_ID && id > 0x1FFFFFFFu))
        return 1u;

    is_fd = (hfdcan->Init.FrameFormat != FDCAN_FRAME_CLASSIC);

    if (!is_fd) {
        if (len > 8u)
            return 1u;
        pTxHeader.DataLength = len;
        pTxHeader.FDFormat = FDCAN_CLASSIC_CAN;
        pTxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    } else {
        pTxHeader.FDFormat = FDCAN_FD_CAN;
        pTxHeader.BitRateSwitch =
            (hfdcan->Init.FrameFormat == FDCAN_FRAME_FD_BRS) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
        switch (len) {
            case 0: case 1: case 2: case 3: case 4:
            case 5: case 6: case 7: case 8:
                pTxHeader.DataLength = len;
                break;
            case 12: pTxHeader.DataLength = FDCAN_DLC_BYTES_12; break;
            case 16: pTxHeader.DataLength = FDCAN_DLC_BYTES_16; break;
            case 20: pTxHeader.DataLength = FDCAN_DLC_BYTES_20; break;
            case 24: pTxHeader.DataLength = FDCAN_DLC_BYTES_24; break;
            case 32: pTxHeader.DataLength = FDCAN_DLC_BYTES_32; break;
            case 48: pTxHeader.DataLength = FDCAN_DLC_BYTES_48; break;
            case 64: pTxHeader.DataLength = FDCAN_DLC_BYTES_64; break;
            default: return 1u;
        }
    }

    pTxHeader.Identifier = id;
    pTxHeader.IdType = id_type;
    pTxHeader.TxFrameType = FDCAN_DATA_FRAME;
    pTxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    pTxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    pTxHeader.MessageMarker = 0;

    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data) != HAL_OK)
        return 1u;
    return 0u;
}


uint8_t fdcanx_send_data(hcan_t *hfdcan, uint32_t id, uint8_t *data, uint32_t len)
{
    uint32_t id_type = (id <= 0x7FFu) ? FDCAN_STANDARD_ID : FDCAN_EXTENDED_ID;
    return fdcanx_send_frame(hfdcan, id, data, len, id_type);
}


uint8_t fdcanx_send_ext_data(hcan_t *hfdcan, uint32_t id, uint8_t *data, uint32_t len)
{
    return fdcanx_send_frame(hfdcan, id & 0x1FFFFFFFu, data, len, FDCAN_EXTENDED_ID);
}



uint8_t fdcanx_receive(hcan_t *hfdcan, uint16_t *rec_id, uint8_t *buf)
{	
	FDCAN_RxHeaderTypeDef pRxHeader;
	uint8_t len;
	
	if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &pRxHeader, buf)==HAL_OK)
	{
		*rec_id = pRxHeader.Identifier;
		if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_8)
			len = pRxHeader.DataLength;
		else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_12)
			len = 12;
		else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_16)
			len = 16;
		else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_20)
			len = 20;
		else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_24)
			len = 24;
		else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_32)
			len = 32;
		else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_48)
			len = 48;
		else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_64)
			len = 64;
		
		return len;
	}
	return 0;	
}



void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
	if(ErrorStatusITs & FDCAN_IR_BO)
	{
		CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
	}
	if(ErrorStatusITs & FDCAN_IR_EP)
	{
	}
}









