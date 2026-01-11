#include <config/conf.h>
#include <periph/gpio/gpio.hpp>
#include <foundation/sys/dbglog.h>
#include <periph/drivers/serial/uart_early.hpp>
#include <periph/drivers/spi/spi_master.hpp>
#include <isix.h>
#include <periph/dma/dma.hpp>
#include <cstring>

/* ------------ L3GD20 REGISTERS ------------ */
#define GYRO_REG_WHO_AM_I        0x0F
#define GYRO_REG_CTRL1	         0x20
#define GYRO_REG_CTRL2	         0x21
#define GYRO_REG_CTRL3	         0x22
#define GYRO_REG_CTRL4	         0x23
#define GYRO_REG_CTRL5	         0x24
#define GYRO_REG_REFERENCE       0x25
#define GYRO_REG_OUT_TEMP        0x26
#define GYRO_REG_STATUS_REG      0x27
#define GYRO_REG_OUT_X_L         0x28
#define GYRO_REG_OUT_X_H         0x29
#define GYRO_REG_OUT_Y_L         0x2A
#define GYRO_REG_OUT_Y_H         0x2B
#define GYRO_REG_OUT_Z_L         0x2C
#define GYRO_REG_OUT_Z_H         0x2D
#define GYRO_REG_FIFO_CTRL_REG   0x2E
#define GYRO_REG_FIFO_SRC_REG    0x2F
#define GYRO_REG_INT1_CFG        0x30
#define GYRO_REG_INT1_SRC        0x31
#define GYRO_REG_INT1_TSH_XH     0x32
#define GYRO_REG_INT1_TSH_XL     0x33
#define GYRO_REG_INT1_TSH_YH     0x34
#define GYRO_REG_INT1_TSH_YL     0x35
#define GYRO_REG_INT1_TSH_ZH     0x36
#define GYRO_REG_INT1_TSH_ZL     0x37
#define GYRO_REG_INT1_DURATION   0x38

#define L3GD20_SENSITIVITY_2000DPS  0.070f

#define RW_BIT	 	0x80
#define MS_BIT	 	0x40


namespace
{
	/* Initialize the debug USART */
	auto usart_protected_init() -> void
	{
		static isix::mutex m_mtx;
		dblog_init_locked(
				[](int ch, void*) {
					return periph::drivers::uart_early::putc(ch);
				},
				nullptr,
				[]() { m_mtx.lock();  },
				[]() { m_mtx.unlock(); },
				periph::drivers::uart_early::open, "serial0", 115200
		);
	}

	int WriteGyroSPI(periph::drivers::spi_master& spi, uint8_t reg, uint8_t data)
	{
        const uint8_t tx_buffer[2] = {reg, data};
        periph::blk::tx_transfer tran(tx_buffer, sizeof(tx_buffer));
        return spi.transaction(0, tran);
    }

	int ReadGyroSPI(periph::drivers::spi_master& spi, uint8_t start_reg, void* buf, size_t len)
	{
        uint8_t ctrl = start_reg | RW_BIT;
        if(len > 1) ctrl |= MS_BIT;

        char tx_buf[16] = {0}; 
        char rx_buf[16] = {0};

        tx_buf[0] = ctrl;

        periph::blk::trx_transfer tran(tx_buf, rx_buf, len + 1);
        int ret = spi.transaction(0, tran);

        if (ret == 0)
            std::memcpy(buf, &rx_buf[1], len);

        return ret;
    }

	//Task for the led blinking
	auto watch_sensor() -> void
	{
		namespace opt = periph::option;
		int ret {};
		uint8_t rxBuff[16];

		int16_t gyroXaxis = 0;
		int16_t gyroYaxis = 0;
		int16_t gyroZaxis = 0;

		periph::drivers::spi_master spi("spi1");
		do{
			
			/*-------------------- LED INIT --------------------*/
			using namespace periph::gpio;

			setup(num::PD12, mode::out{outtype::pushpull, speed::low});
			setup(num::PD13, mode::out{outtype::pushpull, speed::low});
			setup(num::PD14, mode::out{outtype::pushpull, speed::low});
			setup(num::PD15, mode::out{outtype::pushpull, speed::low});

			dbg_info("LEDS INITIALISED!");

			
			/*-------------------- SPI INIT --------------------*/
			if((ret=spi.set_option(opt::speed(10E6)))<0) {
				break;
			}
			if((ret=spi.set_option(opt::polarity(opt::polarity::low)))<0) {
				break;
			}
			if((ret=spi.set_option(opt::phase(opt::phase::_1_edge)))<0) {
				break;
			}
			if((ret=spi.set_option(opt::dwidth(8)))<0) {
				break;
			}
			if((ret=spi.set_option(opt::bitorder(opt::bitorder::msb)))<0) {
				break;
			}
			if((ret=spi.open(ISIX_TIME_INFINITE))<0) {
				break;
			}			
			dbg_info("SPI INITIALISED!");

			
			/*-------------------- Check GYRO WHO AM I --------------------*/
			if((ret = ReadGyroSPI(spi, GYRO_REG_WHO_AM_I, &rxBuff, 1)) != 0)
				break;
			dbg_info("SPI read who am i = %x", rxBuff[0]);

			// isix::wait_ms(2000);

			/*-------------------- GYRO INIT --------------------*/
			if((ret = WriteGyroSPI(spi, GYRO_REG_CTRL1, 0x0F)) != 0)
				break;
			if((ret = WriteGyroSPI(spi, GYRO_REG_CTRL2, 0x00)) != 0)
				break;
			if((ret = WriteGyroSPI(spi, GYRO_REG_CTRL3, 0x08)) != 0)
				break;
			if((ret = WriteGyroSPI(spi, GYRO_REG_CTRL4, 0x30)) != 0)
				break;
			if((ret = WriteGyroSPI(spi, GYRO_REG_CTRL5, 0x00)) != 0)
				break;

			dbg_info("GYRO INITIALISED!");

			if((ret = ReadGyroSPI(spi, GYRO_REG_CTRL1, &rxBuff, 5)) != 0)
				break;

			dbg_info("RX BUFF[0] = 0x%02x", rxBuff[0]);
			dbg_info("RX BUFF[1] = 0x%02x", rxBuff[1]);
			dbg_info("RX BUFF[2] = 0x%02x", rxBuff[2]);
			dbg_info("RX BUFF[3] = 0x%02x", rxBuff[3]);
			dbg_info("RX BUFF[4] = 0x%02x", rxBuff[4]);


			/*-------------------- READ GYRO DATA  --------------------*/
			for (;;)
			{
				isix::wait_ms(200);
				if((ret = ReadGyroSPI(spi, GYRO_REG_OUT_X_L, &rxBuff, 6)) != 0)
					break;

				// gyroXaxis = (float)((int16_t)((rxBuff[1] << 8) | rxBuff[0])) * L3GD20_SENSITIVITY_2000DPS;
				// gyroYaxis = (float)((int16_t)((rxBuff[3] << 8) | rxBuff[2])) * L3GD20_SENSITIVITY_2000DPS;
				// gyroZaxis = (float)((int16_t)((rxBuff[5] << 8) | rxBuff[4])) * L3GD20_SENSITIVITY_2000DPS;

				gyroXaxis = (int16_t)((rxBuff[1] << 8) | rxBuff[0]);
				gyroYaxis = (int16_t)((rxBuff[3] << 8) | rxBuff[2]);
				gyroZaxis = (int16_t)((rxBuff[5] << 8) | rxBuff[4]);

				dbg_info("gyro X: %i", gyroXaxis);
				dbg_info("gyro Y: %i", gyroYaxis);
				dbg_info("gyro Z: %i", gyroZaxis);

				periph::gpio::set(periph::gpio::num::PD12, ( gyroXaxis >= 500 || gyroXaxis <= -500 ));
				periph::gpio::set(periph::gpio::num::PD13, ( gyroYaxis >= 500 || gyroYaxis <= -500 ));
				periph::gpio::set(periph::gpio::num::PD14, ( gyroZaxis >= 500 || gyroZaxis <= -500 ));
			}
		} while(0);
		
		dbg_info("Init exited with code: %i", ret);
	}

}


// Start main function
auto main() -> int
{
	usart_protected_init();
	// Wait some time before startup
    isix::wait_ms(500);
	static constexpr auto tsk_stack = 1024;
	static constexpr auto tsk_prio = 6;
	static auto watch_task = isix::thread_create_and_run(tsk_stack,tsk_prio,0,watch_sensor);
    dbprintf("<<<< MEMS sensor demo >>>>");
	isix::start_scheduler();
}



