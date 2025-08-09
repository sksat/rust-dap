#![no_std]
#![no_main]

#[rtic::app(device = rp2040_hal::pac, peripherals = true)]
mod app {
    #[cfg(not(feature = "defmt"))]
    use panic_halt as _;
    #[cfg(feature = "defmt")]
    use {defmt_rtt as _, panic_probe as _};

    use rp2040_hal as hal;
    use hal::clocks::Clock;
    use hal::gpio::{Output, Pin, PushPull};
    use hal::pac;

    use hal::usb::UsbBus;
    use usb_device::bus::UsbBusAllocator;

    use rust_dap::{CmsisDap, DapCapabilities};
    use usb_device::prelude::*;
    use usbd_serial::SerialPort;

    use embedded_hal::digital::v2::ToggleableOutputPin;
    use embedded_hal::serial::{Read, Write};

    use rust_dap_rp2040::line_coding::*;
    use rust_dap_rp2040::util::{
        initialize_usb, read_usb_serial_byte_cs, write_usb_serial_byte_cs, UartConfigAndClock,
    };
    #[cfg(all(feature = "swd", feature = "bitbang"))]
    type SwdIoSet = rust_dap_rp2040::util::SwdIoSet<GpioSwClk, GpioSwdIo, GpioReset>;
    #[cfg(all(feature = "swd", not(feature = "bitbang")))]
    type SwdIoSet = rust_dap_rp2040::util::SwdIoSet<GpioSwClk, GpioSwdIo, GpioReset>;
    #[cfg(feature = "jtag")]
    type JtagIoSet = rust_dap_rp2040::util::JtagIoSet<
        JtagTckPin,
        JtagTmsPin,
        JtagTdiPin,
        JtagTdoPin,
        JtagTrstPin,
        JtagResetPin,
    >;
    #[cfg(feature = "swd")]
    type IoSet = SwdIoSet;
    #[cfg(feature = "jtag")]
    type IoSet = JtagIoSet;

    // GPIO mappings
    type GpioUartTx = hal::gpio::bank0::Gpio0;
    type GpioUartRx = hal::gpio::bank0::Gpio1;
    type GpioUsbLed = hal::gpio::bank0::Gpio25;
    // swd
    #[cfg(feature = "swd")]
    type GpioSwClk = hal::gpio::bank0::Gpio23;
    #[cfg(feature = "swd")]
    type GpioSwdIo = hal::gpio::bank0::Gpio24;
    #[cfg(feature = "swd")]
    type GpioReset = hal::gpio::bank0::Gpio29;
    // jtag
    #[cfg(feature = "jtag")]
    type JtagTckPin = hal::gpio::bank0::Gpio23;
    #[cfg(feature = "jtag")]
    type JtagTmsPin = hal::gpio::bank0::Gpio24;
    #[cfg(feature = "jtag")]
    type JtagTdoPin = hal::gpio::bank0::Gpio5;
    #[cfg(feature = "jtag")]
    type JtagTdiPin = hal::gpio::bank0::Gpio6;
    #[cfg(feature = "jtag")]
    type JtagTrstPin = hal::gpio::bank0::Gpio7;
    #[cfg(feature = "jtag")]
    type JtagResetPin = hal::gpio::bank0::Gpio29;

    // UART Interrupt context
    const UART_RX_QUEUE_SIZE: usize = 256;
    const UART_TX_QUEUE_SIZE: usize = 128;
    // UART Shared context
    type UartPins = (
        hal::gpio::Pin<GpioUartTx, hal::gpio::Function<hal::gpio::Uart>>,
        hal::gpio::Pin<GpioUartRx, hal::gpio::Function<hal::gpio::Uart>>,
    );
    type Uart = hal::uart::UartPeripheral<hal::uart::Enabled, pac::UART0, UartPins>;
    pub struct UartReader(hal::uart::Reader<pac::UART0, UartPins>);
    pub struct UartWriter(hal::uart::Writer<pac::UART0, UartPins>);
    unsafe impl Sync for UartReader {}
    unsafe impl Sync for UartWriter {}
    unsafe impl Send for UartReader {}
    unsafe impl Send for UartWriter {}

    #[shared]
    struct Shared {
        uart_reader: Option<UartReader>,
        uart_writer: Option<UartWriter>,
        usb_serial: SerialPort<'static, UsbBus>,
        uart_rx_consumer: heapless::spsc::Consumer<'static, u8, UART_RX_QUEUE_SIZE>,
        uart_tx_producer: heapless::spsc::Producer<'static, u8, UART_TX_QUEUE_SIZE>,
        uart_tx_consumer: heapless::spsc::Consumer<'static, u8, UART_TX_QUEUE_SIZE>,
    }

    #[local]
    struct Local {
        uart_config: UartConfigAndClock,
        uart_rx_producer: heapless::spsc::Producer<'static, u8, UART_RX_QUEUE_SIZE>,
        usb_bus: UsbDevice<'static, UsbBus>,
        usb_dap: CmsisDap<'static, UsbBus, IoSet, 64>,
        usb_led: Pin<GpioUsbLed, Output<PushPull>>,
    }

    #[init(local = [
        uart_rx_queue: heapless::spsc::Queue<u8, UART_RX_QUEUE_SIZE> = heapless::spsc::Queue::new(),
        uart_tx_queue: heapless::spsc::Queue<u8, UART_TX_QUEUE_SIZE> = heapless::spsc::Queue::new(),
        USB_ALLOCATOR: Option<UsbBusAllocator<UsbBus>> = None,
        ])]
    fn init(c: init::Context) -> (Shared, Local, init::Monotonics) {
        let mut resets = c.device.RESETS;
        let sio = hal::Sio::new(c.device.SIO);
        let pins = hal::gpio::Pins::new(
            c.device.IO_BANK0,
            c.device.PADS_BANK0,
            sio.gpio_bank0,
            &mut resets,
        );

        let mut watchdog = hal::Watchdog::new(c.device.WATCHDOG);
        let clocks = hal::clocks::init_clocks_and_plls(
            12_000_000u32,
            c.device.XOSC,
            c.device.CLOCKS,
            c.device.PLL_SYS,
            c.device.PLL_USB,
            &mut resets,
            &mut watchdog,
        )
        .ok()
        .unwrap();

        let uart_pins = (
            pins.gpio0.into_mode::<hal::gpio::FunctionUart>(), // TxD
            pins.gpio1.into_mode::<hal::gpio::FunctionUart>(), // RxD
        );
        let uart_config = UartConfigAndClock {
            config: UartConfig::from(hal::uart::UartConfig::default()),
            clock: clocks.peripheral_clock.freq(),
        };
        let mut uart = hal::uart::UartPeripheral::new(c.device.UART0, uart_pins, &mut resets)
            .enable((&uart_config.config).into(), uart_config.clock)
            .unwrap();
        // Enable RX interrupt. Note that TX interrupt is enabled when some TX data is available.
        uart.enable_rx_interrupt();
        let (uart_reader, uart_writer) = uart.split();
        let uart_reader = Some(UartReader(uart_reader));
        let uart_writer = Some(UartWriter(uart_writer));

        let usb_allocator = UsbBusAllocator::new(hal::usb::UsbBus::new(
            c.device.USBCTRL_REGS,
            c.device.USBCTRL_DPRAM,
            clocks.usb_clock,
            true,
            &mut resets,
        ));
        c.local.USB_ALLOCATOR.replace(usb_allocator);
        let usb_allocator = c.local.USB_ALLOCATOR.as_ref().unwrap();
        #[cfg(feature = "swd")]
        let (usb_serial, usb_dap, usb_bus) = {
            let reset_pin = pins.gpio29.into_floating_input();

            let swdio;
            #[cfg(feature = "bitbang")]
            {
                use rust_dap_rp2040::{swdio_pin::PicoSwdInputPin, util::CycleDelay};
                let swclk_pin = PicoSwdInputPin::new(pins.gpio23.into_floating_input());
                let swdio_pin = PicoSwdInputPin::new(pins.gpio24.into_floating_input());
                let reset_pin = PicoSwdInputPin::new(reset_pin);
                swdio = SwdIoSet::new(swclk_pin, swdio_pin, reset_pin, CycleDelay {});
            }
            #[cfg(not(feature = "bitbang"))]
            {
                let mut swclk_pin = pins.gpio23.into_mode();
                let mut swdio_pin = pins.gpio24.into_mode();
                let mut reset_pin = reset_pin.into_mode();
                swclk_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                swdio_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                reset_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);

                swdio = SwdIoSet::new(c.device.PIO0, swclk_pin, swdio_pin, reset_pin, &mut resets);
            }
            initialize_usb(
                swdio,
                usb_allocator,
                "pico-bridge-swd",
                DapCapabilities::SWD,
            )
        };

        #[cfg(feature = "jtag")]
        let (usb_serial, usb_dap, usb_bus) = {
            let jtagio;
            #[cfg(feature = "bitbang")]
            {
                use rust_dap_rp2040::{swdio_pin::PicoSwdInputPin, util::CycleDelay};
                let tck_pin = PicoSwdInputPin::new(pins.gpio23.into_floating_input());
                let tms_pin = PicoSwdInputPin::new(pins.gpio24.into_floating_input());
                let tdo_pin = PicoSwdInputPin::new(pins.gpio5.into_floating_input());
                let tdi_pin = PicoSwdInputPin::new(pins.gpio6.into_floating_input());
                let trst_pin = PicoSwdInputPin::new(pins.gpio7.into_floating_input());
                let srst_pin = PicoSwdInputPin::new(pins.gpio29.into_floating_input());
                jtagio = JtagIoSet::new(
                    tck_pin,
                    tms_pin,
                    tdi_pin,
                    tdo_pin,
                    trst_pin,
                    srst_pin,
                    CycleDelay {},
                )
            };
            #[cfg(not(feature = "bitbang"))]
            {
                let mut tck_pin = pins.gpio23.into_mode();
                let mut tms_pin = pins.gpio24.into_mode();
                let mut tdo_pin = pins.gpio5.into_mode();
                let mut tdi_pin = pins.gpio6.into_mode();
                let mut trst_pin = pins.gpio7.into_mode();
                let mut srst_pin = pins.gpio29.into_mode();
                tck_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                tms_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                tdo_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                tdi_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                trst_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                srst_pin.set_slew_rate(hal::gpio::OutputSlewRate::Fast);
                jtagio = JtagIoSet::new(
                    c.device.PIO0,
                    tck_pin,
                    tms_pin,
                    tdi_pin,
                    tdo_pin,
                    Some(trst_pin),
                    Some(srst_pin),
                    &mut resets,
                )
            };
            initialize_usb(
                jtagio,
                usb_allocator,
                "pico-bridge-jtag",
                DapCapabilities::JTAG,
            )
        };

        let usb_led = pins.gpio25.into_push_pull_output();
        let (uart_rx_producer, uart_rx_consumer) = c.local.uart_rx_queue.split();
        let (uart_tx_producer, uart_tx_consumer) = c.local.uart_tx_queue.split();

        (
            Shared {
                uart_reader,
                uart_writer,
                usb_serial,
                uart_rx_consumer,
                uart_tx_producer,
                uart_tx_consumer,
            },
            Local {
                uart_config,
                uart_rx_producer,
                usb_bus,
                usb_dap,
                usb_led,
            },
            init::Monotonics(),
        )
    }

    #[idle(shared = [uart_writer, usb_serial, uart_rx_consumer, uart_tx_producer, uart_tx_consumer])]
    fn idle(mut c: idle::Context) -> ! {
        loop {
            (&mut c.shared.usb_serial, &mut c.shared.uart_tx_producer).lock(
                |usb_serial, uart_tx_producer| {
                    while uart_tx_producer.ready() {
                        if let Ok(data) = read_usb_serial_byte_cs(usb_serial) {
                            uart_tx_producer.enqueue(data).unwrap();
                        } else {
                            break;
                        }
                    }
                },
            );
            (&mut c.shared.uart_writer, &mut c.shared.uart_tx_consumer).lock(
                |uart, uart_tx_consumer| {
                    let uart = uart.as_mut().unwrap();
                    while let Some(data) = uart_tx_consumer.peek() {
                        if uart.0.write(*data).is_ok() {
                            uart_tx_consumer.dequeue().unwrap();
                        } else {
                            break;
                        }
                    }
                },
            );

            // Process RX data.
            (&mut c.shared.usb_serial, &mut c.shared.uart_rx_consumer).lock(
                |usb_serial, uart_rx_consumer| {
                    while let Some(data) = uart_rx_consumer.peek() {
                        match write_usb_serial_byte_cs(usb_serial, *data) {
                            Ok(_) => {
                                let _ = uart_rx_consumer.dequeue().unwrap();
                            }
                            _ => break,
                        }
                    }
                    usb_serial.flush().ok();
                },
            );
        }
    }

    #[task(
        binds = UART0_IRQ,
        priority = 1,
        shared = [uart_reader],
        local = [uart_rx_producer],
    )]
    fn uart_irq(mut c: uart_irq::Context) {
        while c.local.uart_rx_producer.ready() {
            if let Ok(data) = c
                .shared
                .uart_reader
                .lock(|uart| uart.as_mut().unwrap().0.read())
            {
                let _ = c.local.uart_rx_producer.enqueue(data).ok();
            } else {
                break;
            }
        }
    }

    #[task(
        binds = USBCTRL_IRQ,
        priority = 2,
        shared = [uart_reader, uart_writer, usb_serial, uart_rx_consumer, uart_tx_producer, uart_tx_consumer],
        local = [usb_bus, usb_dap, uart_config, usb_led],
    )]
    fn usbctrl_irq(mut c: usbctrl_irq::Context) {
        let poll_result = c
            .shared
            .usb_serial
            .lock(|usb_serial| c.local.usb_bus.poll(&mut [usb_serial, c.local.usb_dap]));
        if !poll_result {
            return;
        }
        // Process DAP commands.
        c.local.usb_dap.process().ok();

        // Process TX data.
        (&mut c.shared.usb_serial, &mut c.shared.uart_tx_producer).lock(
            |usb_serial, uart_tx_producer| {
                while uart_tx_producer.ready() {
                    if let Ok(data) = read_usb_serial_byte_cs(usb_serial) {
                        uart_tx_producer.enqueue(data).unwrap();
                    } else {
                        break;
                    }
                }
            },
        );
        (&mut c.shared.uart_writer, &mut c.shared.uart_tx_consumer).lock(
            |uart, uart_tx_consumer| {
                let uart = uart.as_mut().unwrap();
                while let Some(data) = uart_tx_consumer.peek() {
                    if uart.0.write(*data).is_ok() {
                        uart_tx_consumer.dequeue().unwrap();
                    } else {
                        break;
                    }
                }
            },
        );

        // Process RX data.
        (&mut c.shared.usb_serial, &mut c.shared.uart_rx_consumer).lock(
            |usb_serial, uart_rx_consumer| {
                while let Some(data) = uart_rx_consumer.peek() {
                    match write_usb_serial_byte_cs(usb_serial, *data) {
                        Ok(_) => {
                            let _ = uart_rx_consumer.dequeue().unwrap();
                        }
                        _ => break,
                    }
                }
                usb_serial.flush().ok();
            },
        );

        // Check if the UART transmitter must be re-configured.
        if let Ok(expected_config) = c
            .shared
            .usb_serial
            .lock(|usb_serial| UartConfig::try_from(usb_serial.line_coding()))
        {
            let config = c.local.uart_config.config;
            if expected_config != config {
                (&mut c.shared.uart_reader, &mut c.shared.uart_writer).lock(|reader, writer| {
                    reader.as_mut().unwrap().0.disable_rx_interrupt();
                    let disabled =
                        Uart::join(reader.take().unwrap().0, writer.take().unwrap().0).disable();
                    let enabled = disabled
                        .enable((&expected_config).into(), c.local.uart_config.clock)
                        .unwrap();
                    c.local.uart_config.config = expected_config;
                    let (new_reader, new_writer) = enabled.split();
                    reader.replace(UartReader(new_reader));
                    writer.replace(UartWriter(new_writer));
                    reader.as_mut().unwrap().0.enable_rx_interrupt();
                });
            }
        }

        c.local.usb_led.toggle().ok();
    }
}