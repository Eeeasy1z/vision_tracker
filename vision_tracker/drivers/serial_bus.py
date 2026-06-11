"""
单线串口总线管理模块

MaixCam 使用一个 UART TX 引脚，连接到步进电机的 RX 引脚。

无需 RX 引脚 —— 本模块仅做下发，不接收应答。
"""

from maix import uart, pinmap, err


class SerialBus:
    """串口总线单例。一个 TX 脚驱动总线上的所有设备。"""

    _instance = None

    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
            cls._instance._initialized = False
        return cls._instance

    def __init__(self, device: str = None, baudrate: int = 115200):
        """
        初始化串口总线（仅 TX）。

        总线拓扑:
            MaixCam TX ──→ Stepper RX

        Args:
            device: 串口设备路径，默认 "/dev/ttyS0"。
            baudrate: 波特率，默认 115200。
        """
        if self._initialized:
            return

        # 只配置 TX 引脚，RX 不用（只发不收）
        # MaixCam: A16 复用为 UART0_TX
        err.check_raise(
            pinmap.set_pin_function("A16", "UART0_TX"),
            "设置引脚 A16 功能为 UART0_TX 失败",
        )

        self._device = device or "/dev/ttyS0"
        self._baudrate = baudrate
        self._uart = uart.UART(self._device, baudrate)
        self._initialized = True

    def send(self, data: bytes):
        """
        向总线广播字节数据。
        总线上的所有设备都会收到，但只有协议匹配的设备会响应。

        Args:
            data: 待发送的字节数据
        """
        if not self._initialized:
            raise RuntimeError("串口未初始化，请先调用 init()")
        self._uart.write(data)

    def deinit(self):
        """释放串口资源。"""
        if self._initialized:
            self._uart = None
            self._initialized = False
            SerialBus._instance = None
