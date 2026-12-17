Справочник API
==============

Сигнатуры и комментарии извлекаются из заголовков ``voltbro/`` при сборке
документации. Здесь показаны публичные члены классов для STM32G4.
Методы базовых классов приведены в их собственных разделах.
Примеры с пояснениями есть в руководстве по :doc:`траекториям <trajectories>`,
:doc:`драйверам <docs>`, :doc:`FOC <control>` и :doc:`настройкам <configuration>`.

.. contents:: На этой странице
   :local:
   :depth: 1

Траектории
----------

.. doxygenstruct:: TrajectoryState
   :show: header-file

.. doxygenclass:: TrajectoryGenerator
   :show: header-file

.. doxygenclass:: RampTrajectory
   :show: header-file

.. doxygenclass:: FilterTrajectory
   :show: header-file

.. doxygenclass:: PolyTrajectory
   :show: header-file

Регуляторы и фильтры
--------------------

.. doxygenstruct:: PIDConfig
   :show: header-file

.. doxygenclass:: PIDRegulator
   :show: header-file

.. doxygenclass:: AbstractFilter
   :show: header-file

.. doxygenclass:: LowPassFilter
   :show: header-file

Двигатели
---------

.. doxygenstruct:: CommonDriverConfig
   :show: header-file

.. doxygenvariable:: FLOAT_INF

.. doxygenstruct:: DriveRuntimeConfig
   :show: header-file

.. doxygenclass:: AbstractMotor
   :show: header-file

.. doxygenfunction:: calculate_angle_simple

.. doxygenenum:: DrivePhase

.. doxygenenum:: SetPointType

.. doxygenstruct:: DriveInfo
   :show: header-file

.. doxygenclass:: BLDCController
   :show: header-file

.. doxygenclass:: SixStepController
   :show: header-file

.. doxygenstruct:: DCDriverConfig
   :show: header-file

.. doxygenclass:: DCMotorController
   :show: header-file

Векторное управление
--------------------

.. doxygenenum:: ServoControlType

.. doxygenstruct:: ServoInputConfig
   :show: header-file

.. doxygenstruct:: ServoCommand
   :show: header-file

.. doxygentypedef:: ServoTrajectoryStorage

.. doxygenfunction:: make_servo_trajectory

.. doxygenfunction:: get_trajectory

.. doxygenstruct:: FiltersConfig
   :show: header-file

.. doxygenstruct:: CalibrationData
   :show: header-file

.. doxygenstruct:: FOCTarget
   :show: header-file

.. doxygenclass:: FOC
   :show: header-file

Плата VBDrive
-------------

.. doxygenenum:: AngleEncoderType

.. doxygenenum:: VBDriveStatus

.. doxygenenum:: ThermalState

.. doxygenclass:: VBInverter
   :show: header-file

.. doxygenclass:: InductiveSensor
   :show: header-file

.. doxygenclass:: VBDrive
   :show: header-file

Шаговые двигатели
-----------------

.. doxygenclass:: StepperBase
   :show: header-file

.. doxygenstruct:: StepperSimpleConfig
   :show: header-file

.. doxygenclass:: StepperMotorSimple
   :show: header-file

.. doxygenstruct:: StepperSPIConfig
   :show: header-file

.. doxygenenum:: tmc5160::MicrostepResolution

.. doxygenstruct:: tmc5160::RegisterConfig
   :show: header-file

.. doxygenstruct:: tmc5160::RegisterWrite
   :show: header-file

.. doxygenfunction:: tmc5160::build_register_config

.. doxygenstruct:: tmc5160::Diagnostics
   :show: header-file

.. doxygenclass:: StepperMotorSPI
   :show: header-file

Сервоприводы и ESC
------------------

.. doxygenclass:: BasicServo
   :show: header-file

.. doxygenclass:: ServoMotor
   :show: header-file

.. doxygenclass:: BLHeli_SController
   :show: header-file

.. doxygenfunction:: arming_sequence(std::shared_ptr<BLHeli_SController>&)

.. doxygenfunction:: arming_sequence(std::array<std::shared_ptr<BLHeli_SController>, 2>&)

.. doxygenfunction:: calibration_sequence(std::shared_ptr<BLHeli_SController>&)

.. doxygenfunction:: calibration_sequence(std::array<std::shared_ptr<BLHeli_SController>, 2>&)

.. doxygenclass:: Impeller
   :show: header-file

Энкодеры
--------

.. doxygenclass:: GenericEncoder
   :show: header-file

.. doxygenenum:: HallPhase

.. doxygenenum:: EncoderStep

.. doxygenvariable:: NONE_UINT16

.. doxygenclass:: HallSensor
   :show: header-file

.. doxygenclass:: DCIncrementalEncoder
   :show: header-file

.. doxygenclass:: ASxxxx
   :show: header-file

.. doxygenenum:: AS5047PParams

.. doxygenclass:: AS5047P
   :show: header-file

.. doxygenenum:: AS5048AParams

.. doxygenclass:: AS5048A
   :show: header-file

Периферия
---------

.. doxygenclass:: GpioPin
   :show: header-file

.. doxygenclass:: SPIMixin
   :show: header-file

.. doxygenclass:: BaseInverter
   :show: header-file

.. doxygenclass:: Inverter
   :show: header-file

.. doxygenclass:: STSPIN32G4
   :show: header-file

Конфигурация и память
---------------------

.. doxygenclass:: EEPROM
   :show: header-file

.. doxygenstruct:: BaseConfigData
   :show: header-file

.. doxygenfunction:: voltbro_serial_baud_valid

.. doxygenfunction:: voltbro_base_config_valid

.. doxygenfunction:: voltbro_can_nominal_prescaler

.. doxygenfunction:: voltbro_can_data_prescaler

.. doxygenclass:: ConfigManager
   :show: header-file

.. doxygenstruct:: PinInfo
   :show: header-file

.. doxygenfunction:: pin_state

.. doxygenclass:: ConfigFromPins
   :show: header-file

.. doxygenclass:: UARTResponseAccumulator
   :show: header-file

Математика
----------

.. doxygenfunction:: Park

.. doxygenfunction:: InvPark

.. doxygenfunction:: Clarke

.. doxygenfunction:: InvClarke

.. doxygenfunction:: dq0

.. doxygenfunction:: abc

.. doxygenfunction:: svm

.. doxygenfunction:: limit_norm

.. doxygenfunction:: float_to_uint

.. doxygenfunction:: uint_to_float

.. doxygenfunction:: mfmod

.. doxygenfunction:: fast_abs

Время и диагностика
-------------------

.. doxygenstruct:: profiling::Sample
   :show: header-file

.. doxygenfunction:: profiling::cycles

.. doxygenfunction:: profiling::init_cycles

.. doxygenfunction:: profiling::sample_cycles

.. doxygenstruct:: profiling::RollingFrequency
   :show: header-file
   :members: record, rate, windows

.. doxygenstruct:: profiling::IntervalStats
   :show: header-file

.. doxygenfunction:: profiling::mark_stack

.. doxygenfunction:: profiling::stack_usage

Вспомогательные типы
--------------------

.. doxygentypedef:: pin

.. doxygentypedef:: pwm_channel

.. doxygentypedef:: dac_channel

.. doxygentypedef:: tim_register

.. doxygentypedef:: encoder_data

.. doxygentypedef:: millis

.. doxygentypedef:: micros

.. doxygenfunction:: is_close(float, float)

.. doxygenfunction:: is_close(float, float, float)

.. doxygenfunction:: to_underlying

.. doxygenfunction:: subtract_64

.. doxygenfunction:: dac_value

.. doxygenclass:: ReservedObject
   :show: header-file
