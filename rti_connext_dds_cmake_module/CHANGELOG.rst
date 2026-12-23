^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rti_connext_dds_cmake_module
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.4.0 (2026-12-23)
------------------
* Remove the packages rmw_connextdds_common and rmw_connextddsmicro (`#279 <https://github.com/ros2/rmw_connextdds/issues/279>`_)
  * Remove the packages rmw_connextdds_common and rmw_connextddsmicro, along with all references to Connext Micro.
  * Fix formatting
* Contributors: Francisco Gallego Salido

1.3.3 (2026-12-11)
------------------
* Update maintainers list: Remove Andrea Sorbini as maintainer (moved to author) and add both Francisco Gallego and Olivia Dorencz as current maintainers (`#274 <https://github.com/ros2/rmw_connextdds/issues/274>`_)
* Contributors: Francisco Gallego Salido

1.3.2 (2026-11-30)
------------------

1.3.1 (2026-11-03)
------------------
* Use the SPDX identifier Apache-2.0 in package.xml license tags (`#258 <https://github.com/ros2/rmw_connextdds/issues/258>`_)
* Contributors: Michael Carroll

1.3.0 (2026-05-07)
------------------

1.2.5 (2026-04-14)
------------------

* Update Connext from 7.3.0 to 7.7.0, disable monitoring library by default, and use synchronous publishing mode (`#219 <https://github.com/ros2/rmw_connextdds/issues/219>`_)

* Contributors: Francisco Gallego Salido

1.2.4 (2025-11-18)
------------------

1.2.3 (2025-10-20)
------------------

1.2.2 (2025-07-29)
------------------
* Fix cmake deprecation (`#198 <https://github.com/ros2/rmw_connextdds/issues/198>`_)
* Contributors: mosfet80

1.2.1 (2025-07-01)
------------------

1.2.0 (2025-04-25)
------------------

1.1.0 (2025-04-18)
------------------
* Update Connext to 7.3.0 (`#181 <https://github.com/ros2/rmw_connextdds/issues/181>`_)
* Contributors: lobolanja

1.0.1 (2025-03-11)
------------------

1.0.0 (2025-02-18)
------------------

0.25.1 (2025-02-17)
-------------------

0.25.0 (2024-12-20)
-------------------

0.24.2 (2024-10-03)
-------------------
* Quiet a warning when CONNEXTDDS_DIR or NDDSHOME is not found. (`#158 <https://github.com/ros2/rmw_connextdds/issues/158>`_)
* Contributors: Chris Lalancette

0.24.1 (2024-07-29)
-------------------

0.24.0 (2024-06-17)
-------------------

0.23.0 (2024-04-26)
-------------------

0.22.0 (2024-04-09)
-------------------

0.21.0 (2024-03-28)
-------------------

0.20.1 (2024-03-09)
-------------------

0.20.0 (2024-01-24)
-------------------

0.19.0 (2023-11-06)
-------------------

0.18.0 (2023-10-04)
-------------------

0.17.0 (2023-08-21)
-------------------

0.16.0 (2023-07-11)
-------------------

0.15.1 (2023-05-11)
-------------------
* Use unified approach for checking the existence of environment variables (`#105 <https://github.com/ros2/rmw_connextdds/issues/105>`_)
* Contributors: Christopher Wecht

0.15.0 (2023-04-27)
-------------------

0.14.0 (2023-04-12)
-------------------

0.13.0 (2022-11-02)
-------------------

0.12.1 (2022-09-13)
-------------------

0.12.0 (2022-05-03)
-------------------

0.11.1 (2022-04-26)
-------------------

0.11.0 (2022-04-08)
-------------------

0.10.0 (2022-03-28)
-------------------

0.9.0 (2022-03-01)
------------------

0.8.3 (2022-02-10)
------------------
* Update rti-connext-dds dependency to 6.0.1. (`#71 <https://github.com/ros2/rmw_connextdds/issues/71>`_)
* Contributors: Steven! Ragnarök

0.8.2 (2022-01-14)
------------------

0.8.1 (2021-11-19)
------------------

0.8.0 (2021-09-15)
------------------

0.7.0 (2021-06-04)
------------------

0.6.1 (2021-04-26)
------------------

0.6.0 (2021-04-11)
------------------

0.5.0 (2021-04-06)
------------------

0.4.0 (2021-03-25)
------------------

0.3.1 (2021-03-15)
------------------
* Pass ``-Wl,--no-as-needed`` for system dependencies of Connext 5.3.1.
* Set ``IMPORTED_NO_SONAME true`` for Connext 5.3.1 imported library target.

0.3.0 (2021-03-12)
------------------
* Add ``<buildtool_export_depend>`` for ``ament_cmake``.
* Add ``<depend>`` for ``rti-connext-dds-5.3.1``

0.2.1 (2021-03-11)
------------------

0.2.0 (2021-03-10)
------------------
* Add dependency from rti-connext-dds-5.3.1.

0.1.1 (2021-03-10)
------------------

0.1.0 (2021-03-10)
------------------
* Initial release.
