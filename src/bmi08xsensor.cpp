// bmi08xsensor.cpp
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// ----------------------------------------------------------------------------
//
//  The chip file of the BMI08x driver: the BMI085 and BMI088 with Bosch's
//  BMI08x Sensor API (github.com/boschsensortec/BMI08x_SensorAPI), and
//  their simulated sensor. See imusensor.h.
//
//  The accelerometer and the gyroscope of a BMI085/BMI088 are two chips in
//  one package: each has its own I2C address (or SPI chip select). Bus 0
//  is the accelerometer, bus 1 the gyroscope.
//

#include <cmath>
#include <vector>

#include <stdio.h>
#include <string.h>

#include "bmi08.h"
#include "bmi08x.h"
#include "imusensor.h"

#define BMI085_CHIP 1
#define BMI088_CHIP 2

// Temperature: 11 bits (MSB, then the three high bits of LSB), 0.125 °C,
// 23 °C at 0. The value of 0x80 0x00 (-1024) means there is none.
#define BMI08_TEMPERATURE_INVALID (-1024)

static const int g_bmi085Ranges[] = { 2, 4, 8, 16 };
static const int g_bmi088Ranges[] = { 3, 6, 12, 24 };

// A description of a Bosch API error
static std::string
fmtError(const char *what, int8_t rslt)
{
  switch (rslt) {
    case BMI08_E_COM_FAIL:
      return IMU_NO_ANSWER;
    case BMI08_E_DEV_NOT_FOUND:
      return "is not a BMI085 or BMI088 (wrong accelerometer or gyroscope chip id)";
    case BMI08_E_INVALID_CONFIG:
      return "refused the data rate, filter or range";
    default: {
      char buf[80];
      snprintf(buf, sizeof(buf), "failed in the %s (Bosch API error %d)", what, rslt);
      return buf;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// CBmi08x
//

class CBmi08x : public CImu {

public:
  CBmi08x(int chip)
    : CImu(chip)
  {
    memset(&m_dev, 0, sizeof(m_dev));
    m_ctx[0].p      = this;
    m_ctx[0].bus    = IMU_BUS_MAIN;
    m_ctx[1].p      = this;
    m_ctx[1].bus    = IMU_BUS_GYRO;
    m_accelRangeReg = 0;
    m_gyroRangeReg  = 0;
  }

  bool init(const imu_settings_t &settings, std::string &errmsg);
  bool readData(imu_data_t &data);

  /*!
    @brief Read the accelerometer's chip id without the Bosch API
    @return true if the accelerometer answered
  */
  bool readAccelChipId(uint8_t &id);

  /*!
    @brief Read the gyroscope's chip id without the Bosch API
    @return true if the gyroscope answered
  */
  bool readGyroChipId(uint8_t &id);

protected:
  void simReset(void) { simResetBus(IMU_BUS_MAIN), simResetBus(IMU_BUS_GYRO); }
  void simData(int bus);
  void simWriteReg(int bus, uint8_t reg, uint8_t value);

private:
  // The bus functions of the Bosch API: intf_ptr is the accelerometer's or
  // the gyroscope's context
  struct context_t {
    CBmi08x *p;
    int bus;
  };
  static BMI08_INTF_RET_TYPE apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr);
  static BMI08_INTF_RET_TYPE apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr);
  static void apiDelay(uint32_t period, void *intf_ptr);

  /*!
    @brief Simulated sensor: the registers of one bus after power on or a
      soft reset
  */
  void simResetBus(int bus);

  struct bmi08_dev m_dev;  // The Bosch API's device
  context_t m_ctx[2];      // The bus contexts
  uint8_t m_accelRangeReg; // The ACC_RANGE value of the settings
  uint8_t m_gyroRangeReg;  // The GYRO_RANGE value of the settings
};

///////////////////////////////////////////////////////////////////////////////
// Chip information
//

bool
CImu::chipFromName(const std::string &name, int &chip)
{
  std::string lower;
  for (char c : name) {
    lower += static_cast<char>(tolower(static_cast<unsigned char>(c)));
  }
  if ("auto" == lower) {
    chip = IMU_CHIP_AUTO;
    return true;
  }
  if ("bmi085" == lower) {
    chip = BMI085_CHIP;
    return true;
  }
  if ("bmi088" == lower) {
    chip = BMI088_CHIP;
    return true;
  }
  return false;
}

const char *
CImu::chipName(int chip)
{
  return (BMI085_CHIP == chip) ? "BMI085" : (BMI088_CHIP == chip) ? "BMI088" : "unknown chip";
}

const char *
CImu::chipNames(void)
{
  return "auto, bmi085 or bmi088";
}

const char *
CImu::chipList(void)
{
  return "BMI085 or BMI088";
}

bool
CImu::isValidAccelRange(int range)
{
  for (int r : g_bmi085Ranges) {
    if (r == range) {
      return true;
    }
  }
  for (int r : g_bmi088Ranges) {
    if (r == range) {
      return true;
    }
  }
  return false;
}

const char *
CImu::accelRanges(void)
{
  return "2, 4, 8 or 16 (BMI085), or 3, 6, 12 or 24 (BMI088)";
}

uint8_t
CImu::defaultAddress(int /*chip*/)
{
  return BMI08_ACCEL_I2C_ADDR_PRIMARY;
}

uint8_t
CImu::defaultGyroAddress(int /*chip*/)
{
  return BMI08_GYRO_I2C_ADDR_PRIMARY;
}

bool
CImu::hasGyroBus(void)
{
  return true;
}

std::vector<std::pair<uint8_t, uint8_t>>
CImu::autodetectAddresses(void)
{
  return { { BMI08_ACCEL_I2C_ADDR_PRIMARY, BMI08_GYRO_I2C_ADDR_PRIMARY },
           { BMI08_ACCEL_I2C_ADDR_SECONDARY, BMI08_GYRO_I2C_ADDR_SECONDARY } };
}

CImu *
CImu::newChip(int chip)
{
  return new CBmi08x(chip);
}

int
CImu::simDefaultChip(void)
{
  return BMI088_CHIP;
}

bool
CImu::probe(const imu_where_t &where, uint32_t spiSpeed, int &chip, uint8_t &id, std::string &errmsg)
{
  CBmi08x sensor(IMU_CHIP_AUTO);
  chip = IMU_CHIP_AUTO;
  if (!sensor.openBus(where, spiSpeed, errmsg)) {
    return false;
  }
  if (!sensor.readAccelChipId(id)) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if (BMI085_ACCEL_CHIP_ID == id) {
    chip = BMI085_CHIP;
  }
  else if (BMI088_ACCEL_CHIP_ID == id) {
    chip = BMI088_CHIP;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Bus functions of the Bosch API
//

BMI08_INTF_RET_TYPE
CBmi08x::apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  context_t *c = static_cast<context_t *>(intf_ptr);
  return (NULL == c) ? -1 : c->p->busRead(c->bus, reg, pdata, len);
}

BMI08_INTF_RET_TYPE
CBmi08x::apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf_ptr)
{
  context_t *c = static_cast<context_t *>(intf_ptr);
  return (NULL == c) ? -1 : c->p->busWrite(c->bus, reg, pdata, len);
}

void
CBmi08x::apiDelay(uint32_t period, void *intf_ptr)
{
  context_t *c = static_cast<context_t *>(intf_ptr);
  if (NULL != c) {
    c->p->busDelayUs(period);
  }
}

///////////////////////////////////////////////////////////////////////////////
// readAccelChipId, readGyroChipId
//

bool
CBmi08x::readAccelChipId(uint8_t &id)
{
  id = 0;
  if (isSpi()) {
    // The accelerometer starts in I2C mode: a rising edge of its chip select
    // puts it in SPI mode (a first read). On SPI its reads give a dummy
    // byte first.
    uint8_t buf[2] = { 0, 0 };
    busRead(IMU_BUS_MAIN, 0x80 | BMI08_REG_ACCEL_CHIP_ID, buf, 2);
    if (0 != busRead(IMU_BUS_MAIN, 0x80 | BMI08_REG_ACCEL_CHIP_ID, buf, 2)) {
      return false;
    }
    id = buf[1];
    return true;
  }
  return 0 == busRead(IMU_BUS_MAIN, BMI08_REG_ACCEL_CHIP_ID, &id, 1);
}

bool
CBmi08x::readGyroChipId(uint8_t &id)
{
  id = 0;
  return 0 == busRead(IMU_BUS_GYRO, (isSpi() ? 0x80 : 0) | BMI08_REG_GYRO_CHIP_ID, &id, 1);
}

///////////////////////////////////////////////////////////////////////////////
// init
//

bool
CBmi08x::init(const imu_settings_t &settings, std::string &errmsg)
{
  m_bInitialized = false;
  if (!m_bOpen) {
    errmsg = "is not open";
    return false;
  }
  bool bmi085 = (BMI085_CHIP == m_chip);

  uint8_t id = 0;
  if (!readAccelChipId(id)) {
    errmsg = "accelerometer " IMU_NO_ANSWER;
    return false;
  }
  uint8_t want = bmi085 ? BMI085_ACCEL_CHIP_ID : BMI088_ACCEL_CHIP_ID;
  if (want != id) {
    char buf[100];
    snprintf(buf,
             sizeof(buf),
             "accelerometer chip id is 0x%02X, not 0x%02X: not a %s%s",
             id,
             want,
             chipName(m_chip),
             ((BMI085_ACCEL_CHIP_ID == id) || (BMI088_ACCEL_CHIP_ID == id))
               ? ((BMI085_ACCEL_CHIP_ID == id) ? " (a BMI085)" : " (a BMI088)")
               : "");
    errmsg = buf;
    return false;
  }
  if (!readGyroChipId(id)) {
    errmsg = "gyroscope " IMU_NO_ANSWER;
    return false;
  }
  if (BMI08_GYRO_CHIP_ID != id) {
    char buf[80];
    snprintf(buf, sizeof(buf), "gyroscope chip id is 0x%02X, not 0x%02X", id, BMI08_GYRO_CHIP_ID);
    errmsg = buf;
    return false;
  }

  memset(&m_dev, 0, sizeof(m_dev));
  m_dev.intf           = isSpi() ? BMI08_SPI_INTF : BMI08_I2C_INTF;
  m_dev.variant        = bmi085 ? BMI085_VARIANT : BMI088_VARIANT;
  m_dev.intf_ptr_accel = &m_ctx[IMU_BUS_MAIN];
  m_dev.intf_ptr_gyro  = &m_ctx[IMU_BUS_GYRO];
  m_dev.read           = apiRead;
  m_dev.write          = apiWrite;
  m_dev.delay_us       = apiDelay;

  // Check the chip ids and reset both parts
  int8_t rslt = bmi08xa_init(&m_dev);
  if (BMI08_OK == rslt) {
    rslt = bmi08g_init(&m_dev);
  }
  if (BMI08_OK == rslt) {
    rslt = bmi08a_soft_reset(&m_dev);
  }
  if (BMI08_OK == rslt) {
    rslt = bmi08g_soft_reset(&m_dev);
  }
  if (BMI08_OK != rslt) {
    errmsg = fmtError("init", rslt);
    return false;
  }

  // Accelerometer on: 100 Hz, normal filter
  int range =
    bmi085 ? pickRange(settings.accelRange, g_bmi085Ranges, 4) : pickRange(settings.accelRange, g_bmi088Ranges, 4);
  int code = 0;
  for (int i = 0; i < 4; i++) {
    if ((bmi085 ? g_bmi085Ranges[i] : g_bmi088Ranges[i]) == range) {
      code = i; // 2/3 g is 0, ... 16/24 g is 3 (BMI085/BMI088_ACCEL_RANGE_*)
    }
  }
  m_dev.accel_cfg.power = BMI08_ACCEL_PM_ACTIVE;
  m_dev.accel_cfg.odr   = BMI08_ACCEL_ODR_100_HZ;
  m_dev.accel_cfg.bw    = BMI08_ACCEL_BW_NORMAL;
  m_dev.accel_cfg.range = static_cast<uint8_t>(code);
  rslt                  = bmi08a_set_power_mode(&m_dev);
  if (BMI08_OK == rslt) {
    rslt = bmi08xa_set_meas_conf(&m_dev);
  }
  if (BMI08_OK != rslt) {
    errmsg = fmtError("accelerometer configuration", rslt);
    return false;
  }

  // Gyroscope: normal mode, 100 Hz with a 32 Hz filter
  m_dev.gyro_cfg.power = BMI08_GYRO_PM_NORMAL;
  m_dev.gyro_cfg.odr   = BMI08_GYRO_BW_32_ODR_100_HZ;
  m_dev.gyro_cfg.bw    = BMI08_GYRO_BW_32_ODR_100_HZ;
  m_dev.gyro_cfg.range = (125 == settings.gyroRange)    ? BMI08_GYRO_RANGE_125_DPS
                         : (250 == settings.gyroRange)  ? BMI08_GYRO_RANGE_250_DPS
                         : (500 == settings.gyroRange)  ? BMI08_GYRO_RANGE_500_DPS
                         : (1000 == settings.gyroRange) ? BMI08_GYRO_RANGE_1000_DPS
                                                        : BMI08_GYRO_RANGE_2000_DPS;
  rslt                 = bmi08g_set_power_mode(&m_dev);
  if (BMI08_OK == rslt) {
    rslt = bmi08g_set_meas_conf(&m_dev);
  }
  if (BMI08_OK != rslt) {
    errmsg = fmtError("gyroscope configuration", rslt);
    return false;
  }

  m_accelRangeReg       = m_dev.accel_cfg.range;
  m_gyroRangeReg        = m_dev.gyro_cfg.range;
  m_settings            = settings;
  m_settings.accelRange = range;
  m_settings.gyroRange  = isValidGyroRange(settings.gyroRange) ? settings.gyroRange : 2000;
  m_bInitialized        = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// readData
//

bool
CBmi08x::readData(imu_data_t &data)
{
  memset(&data, 0, sizeof(data));
  if (!m_bInitialized) {
    return false;
  }

  // A part that has been reset (a power dip) must be set up again: the
  // accelerometer is then off, and both have their first range
  uint8_t pwr = 0, arange = 0, grange = 0;
  if ((BMI08_OK != bmi08a_get_set_regs(BMI08_REG_ACCEL_PWR_CTRL, &pwr, 1, &m_dev, GET_FUNC)) ||
      (BMI08_OK != bmi08a_get_set_regs(BMI08_REG_ACCEL_RANGE, &arange, 1, &m_dev, GET_FUNC)) ||
      (BMI08_OK != bmi08g_get_regs(BMI08_REG_GYRO_RANGE, &grange, 1, &m_dev)) || (BMI08_ACCEL_POWER_ENABLE != pwr) ||
      (m_accelRangeReg != (arange & 0x03)) || (m_gyroRangeReg != (grange & BMI08_GYRO_RANGE_MASK))) {
    return false;
  }

  struct bmi08_sensor_data accel;
  struct bmi08_sensor_data gyro;
  if ((BMI08_OK != bmi08a_get_data(&accel, &m_dev)) || (BMI08_OK != bmi08g_get_data(&gyro, &m_dev))) {
    return false;
  }
  double a = m_settings.accelRange * IMU_G / 32768.0;
  double g = m_settings.gyroRange / 32768.0;
  data.ax  = accel.x * a;
  data.ay  = accel.y * a;
  data.az  = accel.z * a;
  data.gx  = gyro.x * g;
  data.gy  = gyro.y * g;
  data.gz  = gyro.z * g;

  // The Bosch API gives the temperature in m°C; its register says when
  // there is none
  uint8_t t[2] = { 0, 0 };
  int32_t mC   = 0;
  if ((BMI08_OK != bmi08a_get_set_regs(BMI08_REG_TEMP_MSB, t, 2, &m_dev, GET_FUNC)) ||
      (BMI08_OK != bmi08a_get_sensor_temperature(&m_dev, &mC))) {
    return false;
  }
  int raw = (t[0] << 3) | (t[1] >> 5);
  if (raw > 1023) {
    raw -= 2048;
  }
  if (BMI08_TEMPERATURE_INVALID != raw) {
    data.bTemperature = true;
    data.temperature  = mC / 1000.0;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// Simulated sensor
//
// Bus 0 is the accelerometer, bus 1 the gyroscope: their chip ids, data,
// temperature, configuration, power and soft reset registers.
//

void
CBmi08x::simResetBus(int bus)
{
  uint8_t *r = m_simRegs[bus & 1];
  memset(r, 0, 256);
  if (IMU_BUS_MAIN == bus) {
    r[BMI08_REG_ACCEL_CHIP_ID]  = (BMI085_CHIP == m_chip) ? BMI085_ACCEL_CHIP_ID : BMI088_ACCEL_CHIP_ID;
    r[BMI08_REG_ACCEL_CONF]     = 0xA8; // 100 Hz, normal filter
    r[BMI08_REG_ACCEL_RANGE]    = 0x01; // 4 g (BMI085), 6 g (BMI088)
    r[BMI08_REG_ACCEL_PWR_CONF] = BMI08_ACCEL_PM_SUSPEND;
    r[BMI08_REG_ACCEL_PWR_CTRL] = BMI08_ACCEL_POWER_DISABLE;
  }
  else {
    r[BMI08_REG_GYRO_CHIP_ID]   = BMI08_GYRO_CHIP_ID;
    r[BMI08_REG_GYRO_RANGE]     = BMI08_GYRO_RANGE_2000_DPS;
    r[BMI08_REG_GYRO_BANDWIDTH] = 0x80; // Bit 7 is always set
    r[BMI08_REG_GYRO_LPM1]      = BMI08_GYRO_PM_NORMAL;
  }
}

void
CBmi08x::simWriteReg(int bus, uint8_t reg, uint8_t value)
{
  uint8_t *r = m_simRegs[bus & 1];
  if (IMU_BUS_MAIN == bus) {
    if (BMI08_REG_ACCEL_SOFTRESET == reg) {
      if (BMI08_SOFT_RESET_CMD == value) {
        simResetBus(IMU_BUS_MAIN);
      }
      return;
    }
    // The registers below 0x40 are read only
    if (reg >= BMI08_REG_ACCEL_CONF) {
      r[reg] = value;
    }
    return;
  }
  if (BMI08_REG_GYRO_SOFTRESET == reg) {
    if (BMI08_SOFT_RESET_CMD == value) {
      simResetBus(IMU_BUS_GYRO);
    }
    return;
  }
  if (BMI08_REG_GYRO_BANDWIDTH == reg) {
    r[reg] = static_cast<uint8_t>(0x80 | value);
    return;
  }
  // The registers below 0x0F are read only
  if (reg >= BMI08_REG_GYRO_RANGE) {
    r[reg] = value;
  }
}

void
CBmi08x::simData(int bus)
{
  uint8_t *a = m_simRegs[IMU_BUS_MAIN];
  uint8_t *g = m_simRegs[IMU_BUS_GYRO];
  bool accelOn =
    (BMI08_ACCEL_POWER_ENABLE == a[BMI08_REG_ACCEL_PWR_CTRL]) && (BMI08_ACCEL_PM_ACTIVE == a[BMI08_REG_ACCEL_PWR_CONF]);
  bool gyroOn = (BMI08_GYRO_PM_NORMAL == g[BMI08_REG_GYRO_LPM1]);

  if (IMU_BUS_MAIN == bus) {
    int code       = a[BMI08_REG_ACCEL_RANGE] & 0x03;
    int accelRange = (BMI085_CHIP == m_chip) ? g_bmi085Ranges[code] : g_bmi088Ranges[code];
    for (int i = 0; i < 3; i++) {
      simPut16(IMU_BUS_MAIN,
               static_cast<uint8_t>(BMI08_REG_ACCEL_X_LSB + 2 * i),
               accelOn ? simCounts(m_simAccel[i], accelRange, 16) : 0);
    }
    // Temperature: MSB first, 0.125 °C steps
    long t = accelOn ? lround((m_simTemperature - 23.0) * 8.0) : BMI08_TEMPERATURE_INVALID;
    t &= 0x7FF;
    a[BMI08_REG_TEMP_MSB]     = static_cast<uint8_t>(t >> 3);
    a[BMI08_REG_TEMP_MSB + 1] = static_cast<uint8_t>((t & 0x07) << 5);
    return;
  }
  static const int gyroRanges[8] = { 2000, 1000, 500, 250, 125, 2000, 2000, 2000 };
  int gyroRange                  = gyroRanges[g[BMI08_REG_GYRO_RANGE] & 0x07];
  for (int i = 0; i < 3; i++) {
    simPut16(IMU_BUS_GYRO,
             static_cast<uint8_t>(BMI08_REG_GYRO_X_LSB + 2 * i),
             gyroOn ? simCounts(m_simGyro[i], gyroRange, 16) : 0);
  }
}
