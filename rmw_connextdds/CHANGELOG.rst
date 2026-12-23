^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmw_connextdds
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.4.0 (2026-12-23)
------------------
* Remove the packages rmw_connextdds_common and rmw_connextddsmicro (`#279 <https://github.com/ros2/rmw_connextdds/issues/279>`_)
  * Remove the packages rmw_connextdds_common and rmw_connextddsmicro, along with all references to Connext Micro.
  * Fix formatting
* Contributors: Francisco Gallego Salido

1.3.3 (2026-12-11)
------------------
* Do not let a stale "no data" result clear a data notification (`#277 <https://github.com/ros2/rmw_connextdds/issues/277>`_)
  The reader's cache cannot be inspected while holding the condition's
  mutex, so the result of has_data() in RMW_Connext_WaitSet::detach(),
  and of taking samples in the loan/return path, may be stale by the
  time it is written to `triggered_data`. If a sample is received in
  between, its notification is overwritten, and the next wait blocks
  until something else wakes it up, even though data is available.
  Count the data notifications received from the reader, and only let a
  "no data" result clear the trigger if no notification arrived since
  the cache was inspected.
  Also update the guard condition used by internal readers while holding
  the condition's mutex, so that it always matches `triggered_data`, and
  a stale "no data" result cannot overwrite a newer notification there
  either.
  This shows up as test_tutorial_parameter_events__rmw_connextdds timing
  out while waiting for the last parameter events.
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Finalize a service's request subscriber before its reply publisher (`#276 <https://github.com/ros2/rmw_connextdds/issues/276>`_)
  The request subscriber's listener notifies the reply publisher of
  "subscription matched" events. RMW_Connext_Service::finalize() deleted
  the publisher first, so a notification delivered by a DDS thread before
  the DataReader was deleted would access the freed publisher, causing an
  occasional segmentation fault when a node is destroyed.
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Wake every wait set a condition is attached to (`#271 <https://github.com/ros2/rmw_connextdds/issues/271>`_)
  * Wake every wait set a condition is attached to
  * Lock attached wait sets without recursion
  ---------
* Update maintainers list: Remove Andrea Sorbini as maintainer (moved to author) and add both Francisco Gallego and Olivia Dorencz as current maintainers (`#274 <https://github.com/ros2/rmw_connextdds/issues/274>`_)
* Contributors: Chris Lalancette, Francisco Gallego Salido, yadunund

1.3.2 (2026-11-30)
------------------
* Remove deprecated RMW_CONNEXT_USE_DEFAULT_PUBLISH_MODE (`#272 <https://github.com/ros2/rmw_connextdds/issues/272>`_)
* Make rmw_send_response take a const response (`#267 <https://github.com/ros2/rmw_connextdds/issues/267>`_)
* Contributors: Christophe Bedard, Tomoya Fujita

1.3.1 (2026-11-03)
------------------
* Revert "Wait for same-participant matches when creating endpoints."
* Wait for same-participant matches when creating endpoints.
* Register multi-line rmw_output_prefixes for the RTI license notice (`#255 <https://github.com/ros2/rmw_connextdds/issues/255>`_)
* Silence MSVC C5033 from the RTI skiplist macro (`#262 <https://github.com/ros2/rmw_connextdds/issues/262>`_)
* deleted ament_export_libraries() (`#260 <https://github.com/ros2/rmw_connextdds/issues/260>`_)
* Use the SPDX identifier Apache-2.0 in package.xml license tags (`#258 <https://github.com/ros2/rmw_connextdds/issues/258>`_)
* Clean up legacy functionality (`#257 <https://github.com/ros2/rmw_connextdds/issues/257>`_)
* Remove rmw_connextdds_common as a dependency of rmw_connextdds (`#254 <https://github.com/ros2/rmw_connextdds/issues/254>`_)
* Add TypeObject V2 tests to Connext RMW, fix initialization of Connext type plugins (`#253 <https://github.com/ros2/rmw_connextdds/issues/253>`_)
* Add Keyed Topics unit tests along with unit tests skeleton (`#247 <https://github.com/ros2/rmw_connextdds/issues/247>`_)
* Switch to C++20 (`#244 <https://github.com/ros2/rmw_connextdds/issues/244>`_)
* Contributors: Chris Lalancette, Ekeno Lokwakai, Francisco Gallego Salido, Michael Carroll, oliviadorenczrti

1.3.0 (2026-05-07)
------------------
* fix: Fixed compilation on MSVC 2022 (`#225 <https://github.com/ros2/rmw_connextdds/issues/225>`_)
* Contributors: Janosch Machowinski

1.2.5 (2026-04-14)
------------------

* Remove default from switch with enum to enable compiler warnings (`#216 <https://github.com/ros2/rmw_connextdds/issues/216>`_)

* Contributors: Tomoya Fujita

1.2.4 (2025-11-18)
------------------
* add : get clients,servers info (`#154 <https://github.com/ros2/rmw_connextdds/issues/154>`_)
* fix: remove superflous `buildtool_export_depend` (`#206 <https://github.com/ros2/rmw_connextdds/issues/206>`_)
* Contributors: Bas Zalmstra, Minju, Lee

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
* Switch buildtool to ament_cmake package (`#183 <https://github.com/ros2/rmw_connextdds/issues/183>`_)
* Export a modern CMake target (`#179 <https://github.com/ros2/rmw_connextdds/issues/179>`_)
* Contributors: Scott K Logan, Shane Loretz

1.0.1 (2025-03-11)
------------------
* Added rmw_event_type_is_supported (`#173 <https://github.com/ros2/rmw_connextdds/issues/173>`_)
* Contributors: Alejandro Hernández Cordero

1.0.0 (2025-02-18)
------------------

0.25.1 (2025-02-17)
-------------------

0.25.0 (2024-12-20)
-------------------

0.24.2 (2024-10-03)
-------------------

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
* Add rmw count clients services impl (`#93 <https://github.com/ros2/rmw_connextdds/issues/93>`_)
* Cleanup context implementation (`#131 <https://github.com/ros2/rmw_connextdds/issues/131>`_)
* Contributors: Chris Lalancette, Minju, Lee

0.17.0 (2023-08-21)
-------------------
* Update to C++17 (`#125 <https://github.com/ros2/rmw_connextdds/issues/125>`_)
* Contributors: Chris Lalancette

0.16.0 (2023-07-11)
-------------------

0.15.1 (2023-05-11)
-------------------

0.15.0 (2023-04-27)
-------------------

0.14.0 (2023-04-12)
-------------------
* Dynamic Subscription (BONUS: Allocators): rmw_connextdds (`#115 <https://github.com/ros2/rmw_connextdds/issues/115>`_)
* Revert "Refactor serialization support to use allocators and refs"
* Refactor serialization support to use allocators and refs
* Add stubs for new rmw interfaces (`#111 <https://github.com/ros2/rmw_connextdds/issues/111>`_)
* Contributors: methylDragon

0.13.0 (2022-11-02)
-------------------
* Add rmw_get_gid_for_client impl (`#92 <https://github.com/ros2/rmw_connextdds/issues/92>`_)
* Contributors: Brian

0.12.1 (2022-09-13)
-------------------

0.12.0 (2022-05-03)
-------------------
* Switch ROS2 -> ROS 2 everywhere (`#83 <https://github.com/ros2/rmw_connextdds/issues/83>`_)
* Contributors: Chris Lalancette

0.11.1 (2022-04-26)
-------------------

0.11.0 (2022-04-08)
-------------------
* Exclude missing sample info fields when building rmw_connextddsmicro (`#79 <https://github.com/ros2/rmw_connextdds/issues/79>`_)
* Update launch_testing_ros output filter prefixes for Connext6 (`#80 <https://github.com/ros2/rmw_connextdds/issues/80>`_)
* Contributors: Andrea Sorbini, Ivan Santiago Paunovic

0.10.0 (2022-03-28)
-------------------
* Add support for user-specified content filters (`#68 <https://github.com/ros2/rmw_connextdds/issues/68>`_)
* add stub for content filtered topic (`#77 <https://github.com/ros2/rmw_connextdds/issues/77>`_)
* Contributors: Andrea Sorbini, Chen Lihui, Ivan Santiago Paunovic

0.9.0 (2022-03-01)
------------------
* Add rmw listener apis (`#44 <https://github.com/rticommunity/rmw_connextdds/issues/44>`_)
* Contributors: iRobot ROS

0.8.3 (2022-02-10)
------------------

0.8.2 (2022-01-14)
------------------

0.8.1 (2021-11-19)
------------------
* Add client/service QoS getters. (`#67 <https://github.com/rticommunity/rmw_connextdds/issues/67>`_)
* Contributors: mauropasse

0.8.0 (2021-09-15)
------------------

0.7.0 (2021-06-04)
------------------
* Add rmw_publisher_wait_for_all_acked support. (`#20 <https://github.com/rticommunity/rmw_connextdds/issues/20>`_)
* Contributors: Barry Xu

0.6.1 (2021-04-26)
------------------

0.6.0 (2021-04-11)
------------------
* Use rmw_qos_profile_unknown when adding entity to graph (`#28 <https://github.com/rticommunity/rmw_connextdds/issues/28>`_)
* Resolve issues identified while investigating `#21 <https://github.com/rticommunity/rmw_connextdds/issues/21>`_ (`#22 <https://github.com/rticommunity/rmw_connextdds/issues/22>`_)
* Use Rolling in README's Quick Start
* Improved implementation of client::is_service_available for Connext Pro
* Only add request header to typecode with Basic req/rep profile
* Remove commented/unused code
* Avoid topic name validation in get_info functions
* Reduce shutdown period to 10ms
* Pass HistoryQosPolicy to graph cache
* Reset error string after looking up type support
* Remove DDS-based WaitSet implementation
* Contributors: Andrea Sorbini, Ivan Santiago Paunovic

0.5.0 (2021-04-06)
------------------
* Merge pull request `#13 <https://github.com/rticommunity/rmw_connextdds/issues/13>`_ from Ericsson/unique_network_flows
* Refactor common API
* Update branch `master` to support Rolling only (`#15 <https://github.com/rticommunity/rmw_connextdds/issues/15>`_)
* Contributors: Ananya Muddukrishna, Andrea Sorbini, William Woodall

0.4.0 (2021-03-25)
------------------
* Add ability to override of endpoint qos settings based on topic name.
* Optimize QoS for reliable large data.
* Only trigger data condition if samples were loaned from reader.
* Alternative WaitSet implementation based on C++ std, selectable at
  compile-time.

0.3.1 (2021-03-15)
------------------

0.3.0 (2021-03-12)
------------------
* Add `<buildtool_export_depend>` for `ament_cmake`.
* Use default `dds.transport.UDPv4.builtin.ignore_loopback_interface`.

0.2.1 (2021-03-11)
------------------
* Renamed environment variables (``RMW_CONNEXT_USE_DEFAULT_PUBLISH_MODE``,
  ``RMW_CONNEXT_LEGACY_RMW_COMPATIBILITY_MODE``).
* Support a list of initial peers via ``RMW_CONNEXT_INITIAL_PEERS``.

0.2.0 (2021-03-10)
------------------

0.1.1 (2021-03-10)
------------------

0.1.0 (2021-03-10)
------------------
* Initial release.
