libvoltbro
==========

Библиотека для управления двигателями на STM32G4. На компьютере можно
рассчитать траекторию и проверить регулятор. На плате те же алгоритмы
работают вместе с энкодерами, инвертором и таймерами.

**Как плавно набрать скорость?** Если разрешить ускорение 2 рад/с²,
за первые 100 мс задание вырастет с нуля до 0,2 рад/с.

.. code-block:: cpp

   RampTrajectory speed(2.0f);
   if (speed.start({0.0f, 0.0f}, 1.0f)) {
       speed.step(0.1f);  // Вернёт 0,2 рад/с
   }

:doc:`Запустите пример без платы <examples>` или
:doc:`соберите библиотеку для STM32 <installation>`.

.. toctree::
   :caption: Первые шаги
   :maxdepth: 1

   examples
   installation

.. toctree::
   :caption: Руководство
   :maxdepth: 1

   trajectories
   docs
   control
   configuration

.. toctree::
   :caption: Справочник
   :maxdepth: 1

   reference
