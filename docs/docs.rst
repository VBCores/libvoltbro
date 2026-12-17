Драйверы и датчики
==================

Класс выбирают по типу двигателя и по тому, как плата передаёт команды.
В последнем столбце указаны модули, которые открывают соответствующие
объявления в заголовках STM32G4.

.. list-table::
   :header-rows: 1
   :widths: 37 36 27

   * - Задача
     - Класс
     - Модули HAL
   * - Бесщёточный двигатель, векторное управление
     - :cpp:class:`FOC`
     - TIM, ADC, CORDIC
   * - Векторное управление на плате VBDrive
     - :cpp:class:`VBDrive`
     - TIM, ADC, CORDIC, SPI, I2C
   * - Шестишаговая коммутация по датчикам Холла
     - :cpp:class:`SixStepController`
     - TIM, ADC
   * - Коллекторный двигатель
     - :cpp:class:`DCMotorController`
     - TIM, DAC
   * - Шаговый двигатель, импульсы STEP и направление DIR
     - :cpp:class:`StepperMotorSimple`
     - TIM
   * - Шаговый двигатель с TMC5160
     - :cpp:class:`StepperMotorSPI`
     - TIM, SPI
   * - Сервопривод с импульсным входом
     - :cpp:class:`BasicServo`
     - TIM

Для ``SixStepController`` заполните все три вывода ``DriveInfo::l_pins``.
Хотя поле имеет тип ``std::optional``, шестишаговая коммутация обращается
к нему при каждом переключении фаз.

Чтение энкодера
---------------

Для AS5047P и AS5048A подготовьте SPI и вывод выбора микросхемы.
Создайте объект энкодера один раз. Вызовите ``init()`` и проверьте
результат ``HAL_OK``. Метод запускает обмен с датчиком.

.. code-block:: cpp

   #include "voltbro/encoders/ASxxxx/AS5047P.hpp"

   encoder_data read_position(AS5047P& encoder) {
       encoder.update_value();
       return encoder.get_value();
   }

``get_value()`` возвращает последний отсчёт в пределах оборота.
``get_revolutions()`` хранит число переходов через границу оборота.
Драйвер ASxxxx распознаёт переход по скачку больше половины диапазона,
поэтому опрашивайте датчик чаще, чем раз в пол-оборота. Если энкодер
уже обслуживает :doc:`FOC <control>`, для чтения последнего отсчёта
достаточно ``motor.get_encoder().get_value()``.

Для инкрементального энкодера используйте :cpp:class:`DCIncrementalEncoder`.
Ему нужны таймер в режиме энкодера и число отсчётов за оборот.

Диагностика TMC5160
-------------------

``update_diagnostics()`` читает регистры по SPI. Проверяйте статус до
вызова ``get_diagnostics()``, иначе можно принять старые данные за новые.

.. code-block:: cpp

   #include "voltbro/motors/stepper/stepper_spi.hpp"

   HAL_StatusTypeDef read_reset_flag(StepperMotorSPI& motor, bool& reset) {
       const auto status = motor.update_diagnostics();
       if (status == HAL_OK) {
           reset = motor.get_diagnostics().has_reset();
       }
       return status;
   }

Для восстановления после сброса есть отдельный вызов ``recover_if_reset()``.
Он повторно читает диагностику и при установленном флаге загружает
конфигурацию, затем сбрасывает флаг.

Длительность импульса сервопривода
----------------------------------

В :cpp:class:`BasicServo` аргумент ``set_pulse()`` лежит в диапазоне от 0
до 1. При ``min_phase = 1000`` и значении 0,5 регистр сравнения получит
1500 отсчётов. Длительность в секундах зависит от частоты счётчика.
После ``stop()`` сохраняется минимальный импульс, таймер продолжает работать.
