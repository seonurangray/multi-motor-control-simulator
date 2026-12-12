#include "board.hpp"
#include "communication.hpp"

namespace motor::firmware::board {
namespace {

constexpr unsigned rx_capacity = 64;
static_assert((rx_capacity & (rx_capacity - 1)) == 0);
FDCAN_HandleTypeDef can{};
UART_HandleTypeDef uart{};
std::uint8_t received_byte = 0;
struct Byte { std::uint8_t value; std::uint32_t ms; };
Byte receive_ring[rx_capacity]{};
volatile unsigned head = 0, tail = 0;
volatile bool rx_error = false;
std::uint32_t previous_byte_ms = 0;
Rs485Receiver stream;

void check(HAL_StatusTypeDef status) {
    if (status != HAL_OK) fatal();
}

void receive_byte() {
    if (HAL_UART_Receive_IT(&uart, &received_byte, 1) != HAL_OK) rx_error = true;
}

std::optional<Received> read_can() {
    if (HAL_FDCAN_GetRxFifoFillLevel(&can, FDCAN_RX_FIFO0) == 0) return std::nullopt;
    FDCAN_RxHeaderTypeDef header{};
    std::array<std::uint8_t, 64> bytes{};
    if (HAL_FDCAN_GetRxMessage(&can, FDCAN_RX_FIFO0, &header, bytes.data()) != HAL_OK
        || header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME
        || header.FDFormat != FDCAN_CLASSIC_CAN || header.DataLength != FDCAN_DLC_BYTES_8) {
        return std::nullopt;
    }
    Packet packet;
    packet.id = static_cast<std::uint16_t>(header.Identifier);
    packet.size = can_size;
    for (unsigned i = 0; i < can_size; ++i) packet.bytes[i] = bytes[i];
    const auto command = decode_packet(Transport::can, packet);
    if (!command || command->opcode != Opcode::target) return std::nullopt;
    return Received{Transport::can, *command};
}

std::optional<Received> read_rs485() {
    if (rx_error) {
        HAL_NVIC_DisableIRQ(USART3_IRQn);
        rx_error = false;
        tail = head;
        stream.reset();
        if (uart.RxState == HAL_UART_STATE_READY) receive_byte();
        HAL_NVIC_EnableIRQ(USART3_IRQn);
    }
    for (unsigned n = 0; n < rx_capacity && tail != head; ++n) {
        __DMB();
        const auto byte = receive_ring[tail];
        tail = (tail + 1u) & (rx_capacity - 1u);
        if (byte.ms - previous_byte_ms > 3) stream.reset();
        previous_byte_ms = byte.ms;
        const auto cmd = stream.push(byte.value);
        if (cmd && cmd->opcode == Opcode::target) return Received{Transport::rs485, *cmd};
    }
    return std::nullopt;
}

}  // namespace

void initialize_communication() {
    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    RCC_PeriphCLKInitTypeDef clocks{};
    clocks.PeriphClockSelection = RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_USART3;
    clocks.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    clocks.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
    check(HAL_RCCEx_PeriphCLKConfig(&clocks));

    GPIO_InitTypeDef pins{};
    pins.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    pins.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOB, &pins);
    pins.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    pins.Pull = GPIO_PULLUP;
    pins.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOC, &pins);
    pins.Pin = GPIO_PIN_14;
    pins.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB, &pins);

    can.Instance = FDCAN1;
    can.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    can.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    can.Init.Mode = FDCAN_MODE_NORMAL;
    can.Init.AutoRetransmission = DISABLE;
    can.Init.NominalPrescaler = 20;
    can.Init.NominalSyncJumpWidth = 2;
    can.Init.NominalTimeSeg1 = 13;
    can.Init.NominalTimeSeg2 = 2;
    can.Init.DataPrescaler = 1;
    can.Init.DataSyncJumpWidth = 1;
    can.Init.DataTimeSeg1 = 1;
    can.Init.DataTimeSeg2 = 1;
    can.Init.StdFiltersNbr = 1;
    can.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    check(HAL_FDCAN_Init(&can));
    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = target_id;
    filter.FilterID2 = 0x7FF;
    check(HAL_FDCAN_ConfigFilter(&can, &filter));
    check(HAL_FDCAN_ConfigGlobalFilter(&can, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE));
    check(HAL_FDCAN_Start(&can));

    uart.Instance = USART3;
    uart.Init.BaudRate = 115200;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Parity = UART_PARITY_NONE;
    uart.Init.Mode = UART_MODE_TX_RX;
    uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart.Init.OverSampling = UART_OVERSAMPLING_16;
    uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    check(HAL_RS485Ex_Init(&uart, UART_DE_POLARITY_HIGH, 2, 2));
    HAL_NVIC_SetPriority(USART3_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    receive_byte();
}

void discard_received() {
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    __HAL_UART_SEND_REQ(&uart, UART_RXDATA_FLUSH_REQUEST);
    tail = head;
    stream.reset();
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    FDCAN_RxHeaderTypeDef header{};
    std::array<std::uint8_t, 64> bytes{};
    const auto queued = HAL_FDCAN_GetRxFifoFillLevel(&can, FDCAN_RX_FIFO0);
    for (unsigned i = 0; i < queued; ++i) {
        if (HAL_FDCAN_GetRxMessage(&can, FDCAN_RX_FIFO0, &header, bytes.data()) != HAL_OK) break;
    }
}

std::optional<Received> receive() {
    // Alternate the preferred link so a busy bus cannot starve the other.
    static bool can_first = false;
    can_first = !can_first;
    auto frame = can_first ? read_can() : read_rs485();
    if (frame) return frame;
    return can_first ? read_rs485() : read_can();
}

void acknowledge(const Received& received) {
    auto command = received.command;
    command.opcode = Opcode::ack;
    const auto packet = encode_packet(received.link, command);
    if (received.link == Transport::can) {
        FDCAN_TxHeaderTypeDef header{};
        header.Identifier = ack_id;
        header.IdType = FDCAN_STANDARD_ID;
        header.TxFrameType = FDCAN_DATA_FRAME;
        header.DataLength = FDCAN_DLC_BYTES_8;
        header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        header.BitRateSwitch = FDCAN_BRS_OFF;
        header.FDFormat = FDCAN_CLASSIC_CAN;
        header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        HAL_FDCAN_AddMessageToTxFifoQ(&can, &header, packet.bytes.data());
    } else {
        HAL_UART_Transmit(&uart, packet.bytes.data(), static_cast<std::uint16_t>(packet.size), 3);
    }
}

extern "C" void USART3_IRQHandler() { HAL_UART_IRQHandler(&uart); }

}  // namespace motor::firmware::board

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* handle) {
    using namespace motor::firmware::board;
    if (handle != &uart) return;
    const unsigned next = (head + 1u) & (rx_capacity - 1u);
    if (next != tail) {
        receive_ring[head] = {received_byte, HAL_GetTick()};
        __DMB();
        head = next;
    } else {
        rx_error = true;
    }
    receive_byte();
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* handle) {
    using namespace motor::firmware::board;
    if (handle == &uart) rx_error = true;
}
