#include <config/conf.h>
#include <periph/gpio/gpio.hpp>
#include <foundation/sys/dbglog.h>
#include <periph/drivers/serial/uart_early.hpp>
#include <periph/drivers/i2c/i2c_master.hpp>
#include <isix.h>
#include <cstring>

/* ------------ I2C ADDR ------------ */
#define I2C_ACC_ADDR 0x32
#define I2C_MAG_ADDR 0x3C

/* ------------ ACC REGISTERS ------------ */
#define ACC_REG_CTRL1_A          0x20
#define ACC_REG_CTRL2_A          0x21
#define ACC_REG_CTRL3_A          0x22
#define ACC_REG_CTRL4_A          0x23
#define ACC_REG_CTRL5_A          0x24
#define ACC_REG_CTRL6_A          0x25
#define ACC_REG_REFERENCE_A      0x26
#define ACC_REG_STATUS_REG_A     0x27
#define ACC_REG_OUT_X_L_A        0x28
#define ACC_REG_OUT_X_H_A        0x29
#define ACC_REG_OUT_Y_L_A        0x2A
#define ACC_REG_OUT_Y_H_A        0x2B
#define ACC_REG_OUT_Z_L_A        0x2C
#define ACC_REG_OUT_Z_H_A        0x2D
#define ACC_REG_FIFO_CTRL_REG_A  0x2E
#define ACC_REG_FIFO_SRC_REG_A   0x2F
#define ACC_REG_INT1_CFG_A       0x30
#define ACC_REG_INT1_SRC_A       0x31
#define ACC_REG_INT1_THS_A       0x32
#define ACC_REG_INT1_DURATION_A  0x33
#define ACC_REG_INT2_CFG_A       0x34
#define ACC_REG_INT2_SRC_A       0x35
#define ACC_REG_INT2_THS_A       0x36
#define ACC_REG_INT2_DURATION_A  0x37
#define ACC_REG_CLICK_CFG_A      0x38
#define ACC_REG_CLICK_SRC_A      0x39
#define ACC_REG_CLICK_THS_A      0x3A
#define ACC_REG_TIME_LIMIT_A     0x3B
#define ACC_REG_TIME_LATENCY_A   0x3C
#define ACC_REG_TIME_WINDOW_A    0x3D

/* ------------ MAG REGISTERS ------------ */
#define MAG_REG_CRA_REG_M        0x00
#define MAG_REG_CRB_REG_M        0x01
#define MAG_REG_MR_REG_M         0x02
#define MAG_REG_OUT_X_H_M        0x03
#define MAG_REG_OUT_X_L_M        0x04
#define MAG_REG_OUT_Z_H_M        0x05
#define MAG_REG_OUT_Z_L_M        0x06
#define MAG_REG_OUT_Y_H_M        0x07
#define MAG_REG_OUT_Y_L_M        0x08
#define MAG_REG_SR_REG_M         0x09
#define MAG_REG_IRA_REG_M        0x0A
#define MAG_REG_IRB_REG_M        0x0B
#define MAG_REG_IRC_REG_M        0x0C
#define MAG_REG_TEMP_OUT_H_M     0x31
#define MAG_REG_TEMP_OUT_L_M     0x32

namespace {
	/* Initialize the debug USART */
	auto usart_protected_init() -> void {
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

	int WriteI2C(periph::drivers::i2c_master& i2c, uint8_t addr, uint8_t reg, uint8_t data)
	{
		const uint8_t tx_buffer[2] = {reg, data};
		periph::blk::tx_transfer tran(tx_buffer, sizeof(tx_buffer));
		
		return i2c.transaction(addr, tran);
	}

	int ReadI2C(periph::drivers::i2c_master& i2c, uint8_t addr, uint8_t start_reg, void* buf, size_t len)
	{
		if(len > 1) start_reg |= 0x80;
		periph::blk::trx_transfer tran(&start_reg, buf, 1, len);
		
		return i2c.transaction(addr, tran);
	}

	//Task for the led blinking
	auto watch_sensor() -> void {
		periph::drivers::i2c_master i2c1("i2c1");
		int ret = 0;
		uint8_t rxBuff[16];

		int16_t accXaxis = 0;
		int16_t accYaxis = 0;
		int16_t accZaxis = 0;

		int16_t accXaxisPrev = 0;
		int16_t accYaxisPrev = 0;
		int16_t accZaxisPrev = 0;

		static constexpr auto IFC_TIMEOUT = 1000;
		do {

			/*-------------------- I2C INIT  --------------------*/
			ret = i2c1.open(IFC_TIMEOUT);
			if(ret) {
				dbg_err("Unable to open i2c device error: %i", ret);
				break;
			}
			ret = i2c1.set_option(periph::option::speed(400'000));
			if(ret) {
				dbg_err("Unable to set i2c option error: %i", ret);
				break;
			}
            dbg_info("I2C INITIALISED!");


			/*-------------------- ACC INIT  --------------------*/
			if((ret = WriteI2C(i2c1, I2C_ACC_ADDR, ACC_REG_CTRL1_A, 0x27)) != 0)
				break;
			dbg_info("ACC INITIALISED!");

			if((ret = ReadI2C(i2c1, I2C_ACC_ADDR, ACC_REG_CTRL1_A, rxBuff, 1)) != 0)
				break;
			dbg_info("RX BUFF[0] = 0x%02x", rxBuff[0]);

			/*-------------------- MAG INIT  --------------------*/
			if((ret = WriteI2C(i2c1, I2C_MAG_ADDR, MAG_REG_MR_REG_M, 0x00)) != 0)
				break;
			dbg_info("MAG INITIALISED!");

			if((ret = ReadI2C(i2c1, I2C_MAG_ADDR, MAG_REG_MR_REG_M, rxBuff, 1)) != 0)
				break;
			dbg_info("RX BUFF[0] = 0x%02x", rxBuff[0]);


			/*-------------------- READ ACC DATA  --------------------*/
			for (;;)
			{
				isix::wait_ms(500);
				if((ret = ReadI2C(i2c1, I2C_ACC_ADDR, ACC_REG_OUT_X_L_A, rxBuff, 6)) != 0)
					break;

				accXaxis = (int16_t)((rxBuff[1] << 8) | rxBuff[0]) >> 4;
				accYaxis = (int16_t)((rxBuff[3] << 8) | rxBuff[2]) >> 4;
				accZaxis = (int16_t)((rxBuff[5] << 8) | rxBuff[4]) >> 4;

				if( ( accXaxis/10 != accXaxisPrev/10 ) || ( accYaxis/10 != accYaxisPrev/10 ) || ( accZaxis/10 != accZaxisPrev/10 ) )
					dbg_info("acc X: %i mg, acc Y: %i mg, acc Z: %i mg", accXaxis, accYaxis, accZaxis);

				accXaxisPrev = accXaxis;
				accYaxisPrev = accYaxis;
				accZaxisPrev = accZaxis;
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
	static auto watch_task = isix::thread_create_and_run(tsk_stack, tsk_prio, 0, watch_sensor);
    dbprintf("<<<< MEMS I2C sensor demo >>>>");
	isix::start_scheduler();
}


