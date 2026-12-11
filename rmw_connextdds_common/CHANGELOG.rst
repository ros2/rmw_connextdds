^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmw_connextdds_common
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* Silence MSVC C5033 from the RTI skiplist macro (`#262 <https://github.com/ros2/rmw_connextdds/issues/262>`_)
* Use the SPDX identifier Apache-2.0 in package.xml license tags (`#258 <https://github.com/ros2/rmw_connextdds/issues/258>`_)
* Add TypeObject V2 tests to Connext RMW, fix initialization of Connext type plugins (`#253 <https://github.com/ros2/rmw_connextdds/issues/253>`_)
* Disable monitoring on Windows, update README to include monitoring env var (`#250 <https://github.com/ros2/rmw_connextdds/issues/250>`_)
* Enable Monitoring Library by default (`#243 <https://github.com/ros2/rmw_connextdds/issues/243>`_)
* Switch to C++20 (`#244 <https://github.com/ros2/rmw_connextdds/issues/244>`_)
* Added new variable RMW_CONNEXT_DISCOVERY_TOPICS_PUBLISH_MODE (`#240 <https://github.com/ros2/rmw_connextdds/issues/240>`_)
* Use reference counting for Topics deletion (`#239 <https://github.com/ros2/rmw_connextdds/issues/239>`_)
* Fix content filtering on Windows with modern Connext DDS (`#226 <https://github.com/ros2/rmw_connextdds/issues/226>`_)
* Contributors: Francisco Gallego Salido, Michael Carroll, oliviadorenczrti

1.3.0 (2026-05-07)
------------------
* fix: Fixed compilation on MSVC 2022 (`#225 <https://github.com/ros2/rmw_connextdds/issues/225>`_)
* Contributors: Janosch Machowinski

1.2.5 (2026-04-14)
------------------

* Add variable ``RMW_CONNEXT_USER_TOPICS_PUBLISH_MODE`` and deprecate ``RMW_CONNEXT_USE_DEFAULT_PUBLISH_MODE`` (`#224 <https://github.com/ros2/rmw_connextdds/issues/224>`_)
* Update Connext from 7.3.0 to 7.7.0, disable monitoring library by default, and use synchronous publishing mode (`#219 <https://github.com/ros2/rmw_connextdds/issues/219>`_)
* Enable property ``dds.ros.demangle_topic_and_type_names`` to announce demangled topic name as topic alias (`#221 <https://github.com/ros2/rmw_connextdds/issues/221>`_)
* Enable content filtering flag (`#223 <https://github.com/ros2/rmw_connextdds/issues/223>`_)
* Remove deprecated security properties and use new ones (`#217 <https://github.com/ros2/rmw_connextdds/issues/217>`_)
* Remove default from switch with enum to enable compiler warnings (`#216 <https://github.com/ros2/rmw_connextdds/issues/216>`_)
* Replace ``DDS_ContentFilter_register_filter`` with ``DDS_DomainParticipant_register_contentfilterI`` (`#215 <https://github.com/ros2/rmw_connextdds/issues/215>`_)
* Remove superfluous ``buildtool_export_depend`` (`#210 <https://github.com/ros2/rmw_connextdds/issues/210>`_)

* Contributors: Barry Xu, Francisco Gallego Salido, Tomoya Fujita

1.2.4 (2025-11-18)
------------------
* add : get clients,servers info (`#154 <https://github.com/ros2/rmw_connextdds/issues/154>`_)
* Contributors: Minju, Lee

1.2.3 (2025-10-20)
------------------
* [rmw_connextdds_common]: Remove <member_of_group>rosidl_interface_packages (`#202 <https://github.com/ros2/rmw_connextdds/issues/202>`_)
* Correctly calculate the size of a serialized key (`#200 <https://github.com/ros2/rmw_connextdds/issues/200>`_)
* Contributors: Chris Lalancette, Francisco Gallego Salido

1.2.2 (2025-07-29)
------------------
* Fix cmake deprecation (`#198 <https://github.com/ros2/rmw_connextdds/issues/198>`_)
* Contributors: mosfet80

1.2.1 (2025-07-01)
------------------
* Fixed serialized minimum sample size callback (`#196 <https://github.com/ros2/rmw_connextdds/issues/196>`_)
* Removed warning (`#187 <https://github.com/ros2/rmw_connextdds/issues/187>`_)
* Contributors: Alejandro Hernández Cordero, Francisco Gallego Salido

1.2.0 (2025-04-25)
------------------

1.1.0 (2025-04-18)
------------------
* Address cpplit and gcc warnings. (`#184 <https://github.com/ros2/rmw_connextdds/issues/184>`_)
* Support topic instances (`#178 <https://github.com/ros2/rmw_connextdds/issues/178>`_)
* Switch buildtool to ament_cmake package (`#183 <https://github.com/ros2/rmw_connextdds/issues/183>`_)
* Discovery race condition mitigation (`#174 <https://github.com/ros2/rmw_connextdds/issues/174>`_)
* Contributors: Francisco Gallego Salido, Scott K Logan, Tomoya Fujita

1.0.1 (2025-03-11)
------------------
* Added rmw_event_type_is_supported (`#173 <https://github.com/ros2/rmw_connextdds/issues/173>`_)
* use rmw_enclave_options_xxx APIs instead. (`#172 <https://github.com/ros2/rmw_connextdds/issues/172>`_)
* fix security certificate error message format. (`#171 <https://github.com/ros2/rmw_connextdds/issues/171>`_)
* Contributors: Alejandro Hernández Cordero, Tomoya Fujita

1.0.0 (2025-02-18)
------------------

0.25.1 (2025-02-17)
-------------------
* Use rmw_security_common (`#167 <https://github.com/ros2/rmw_connextdds/issues/167>`_)
* Use target_link_libraries instead of ament_target_dependencies (`#169 <https://github.com/ros2/rmw_connextdds/issues/169>`_)
* introduce RMW_EVENT_TYPE_MAX in rmw_event_type_t. (`#162 <https://github.com/ros2/rmw_connextdds/issues/162>`_)
* Contributors: Alejandro Hernández Cordero, Shane Loretz, Tomoya Fujita

0.25.0 (2024-12-20)
-------------------
* Instrument client/service for end-to-end request/response tracking (`#163 <https://github.com/ros2/rmw_connextdds/issues/163>`_)
* Contributors: Christophe Bedard

0.24.2 (2024-10-03)
-------------------
* fix: "Failed to parse type hash" message was overly spammy (ros2-50) (`#149 <https://github.com/ros2/rmw_connextdds/issues/149>`_)
* Contributors: Taxo Rubio RTI

0.24.1 (2024-07-29)
-------------------
* remove rmw_localhost_only_t. (`#156 <https://github.com/ros2/rmw_connextdds/issues/156>`_)
* Contributors: Tomoya Fujita

0.24.0 (2024-06-17)
-------------------
* Make rmw_service_server_is_available return RMW_RET_INVALID_ARGUMENT (`#150 <https://github.com/ros2/rmw_connextdds/issues/150>`_)
* Use rmw_namespace_validation_result_string() in rmw_create_node (`#151 <https://github.com/ros2/rmw_connextdds/issues/151>`_)
* Make rmw_destroy_wait_set return RMW_RET_INVALID_ARGUMENT (`#152 <https://github.com/ros2/rmw_connextdds/issues/152>`_)
* Contributors: Christophe Bedard

0.23.0 (2024-04-26)
-------------------

0.22.0 (2024-04-09)
-------------------
* Revert "Mitigate discovery race condition between clients and services (`#132 <https://github.com/ros2/rmw_connextdds/issues/132>`_)" (`#146 <https://github.com/ros2/rmw_connextdds/issues/146>`_)
  This reverts commit 7c95abbfc4559b293ebf5e94e20250bdd99d3ac6.
* Mitigate discovery race condition between clients and services (`#132 <https://github.com/ros2/rmw_connextdds/issues/132>`_)
  * Mitigate discovery race condition between clients and services.
* Add: tracepoint for subscribe serialized_message (`#145 <https://github.com/ros2/rmw_connextdds/issues/145>`_)
  * Add: tracepoint for take_serialized_message
  * Fix: TRACETOOLS_TRACEPOINT args
  * Update rmw_connextdds_common/src/common/rmw_subscription.cpp
  Co-authored-by: Christophe Bedard <bedard.christophe@gmail.com>
* Contributors: Andrea Sorbini, Chris Lalancette, h-suzuki-isp

0.21.0 (2024-03-28)
-------------------
* Support Fast CDR v2 (`#141 <https://github.com/ros2/rmw_connextdds/issues/141>`_)
* Contributors: Miguel Company

0.20.1 (2024-03-09)
-------------------
* Fix the rmw_connextdds_common build with gcc 13.2. (`#142 <https://github.com/ros2/rmw_connextdds/issues/142>`_)
  The most important fix here is to #include <cstdint>,
  but also make sure we #include for all used STL functions.
* Fix basic request reply mapping for ConnextDDS Pro (`#139 <https://github.com/ros2/rmw_connextdds/issues/139>`_)
* Contributors: Chris Lalancette, Christopher Wecht

0.20.0 (2024-01-24)
-------------------
* Add ros2_tracing tracepoints (`#120 <https://github.com/ros2/rmw_connextdds/issues/120>`_)
* Contributors: Christopher Wecht

0.19.0 (2023-11-06)
-------------------
* avoid using dds common public mutex directly (`#134 <https://github.com/ros2/rmw_connextdds/issues/134>`_)
* Fix a couple of warnings pointed out by clang. (`#133 <https://github.com/ros2/rmw_connextdds/issues/133>`_)
* Contributors: Chen Lihui, Chris Lalancette

0.18.0 (2023-10-04)
-------------------
* Add rmw count clients services impl (`#93 <https://github.com/ros2/rmw_connextdds/issues/93>`_)
* Conditional internal API access to support Connext 7+ (`#121 <https://github.com/ros2/rmw_connextdds/issues/121>`_)
* Cleanup context implementation (`#131 <https://github.com/ros2/rmw_connextdds/issues/131>`_)
* Contributors: Andrea Sorbini, Chris Lalancette, Minju, Lee

0.17.0 (2023-08-21)
-------------------
* Fix RMW_Connext_Client::is_service_available for micro (`#130 <https://github.com/ros2/rmw_connextdds/issues/130>`_)
* Update to C++17 (`#125 <https://github.com/ros2/rmw_connextdds/issues/125>`_)
* Pass parameters in the correct order to DDS_DataReader_read in rmw_connextdds_count_unread_samples for micro (`#129 <https://github.com/ros2/rmw_connextdds/issues/129>`_)
* Optimize QoS to improve responsiveness of reliable endpoints (`#26 <https://github.com/ros2/rmw_connextdds/issues/26>`_)
* Clear out errors once we have handled them. (`#126 <https://github.com/ros2/rmw_connextdds/issues/126>`_)
* Contributors: Andrea Sorbini, Chris Lalancette, Christopher Wecht

0.16.0 (2023-07-11)
-------------------
* Add support for listener callbacks (`#76 <https://github.com/ros2/rmw_connextdds/issues/76>`_)
* Contributors: Andrea Sorbini

0.15.1 (2023-05-11)
-------------------

0.15.0 (2023-04-27)
-------------------

0.14.0 (2023-04-12)
-------------------
* [rmw_connextdds] New RMW discovery options (`#108 <https://github.com/ros2/rmw_connextdds/issues/108>`_)
* Call get_type_hash_func (`#113 <https://github.com/ros2/rmw_connextdds/issues/113>`_)
* Type hash distribution during discovery (rep2011) (`#104 <https://github.com/ros2/rmw_connextdds/issues/104>`_)
* Implement matched event (`#101 <https://github.com/ros2/rmw_connextdds/issues/101>`_)
* Add in implementation of inconsistent topic. (`#103 <https://github.com/ros2/rmw_connextdds/issues/103>`_)
* Contributors: Barry Xu, Chris Lalancette, Emerson Knapp, Grey, Michael Carroll

0.13.0 (2022-11-02)
-------------------
* Add rmw_get_gid_for_client impl (`#92 <https://github.com/ros2/rmw_connextdds/issues/92>`_)
* Contributors: Brian

0.12.1 (2022-09-13)
-------------------
* Fix assert statement to allow the seconds field of a DDS_Duration_t to be zero (`#88 <https://github.com/ros2/rmw_connextdds/issues/88>`_)
* Contributors: Michael Jeronimo

0.12.0 (2022-05-03)
-------------------
* Handle 'best_available' QoS policies in common  (`#85 <https://github.com/ros2/rmw_connextdds/issues/85>`_)
* Contributors: Jose Luis Rivero

0.11.1 (2022-04-26)
-------------------
* Resolve build error with RTI Connext DDS 5.3.1 (`#82 <https://github.com/ros2/rmw_connextdds/issues/82>`_)
* Contributors: Andrea Sorbini

0.11.0 (2022-04-08)
-------------------
* Exclude missing sample info fields when building rmw_connextddsmicro (`#79 <https://github.com/ros2/rmw_connextdds/issues/79>`_)
* Properly initialize CDR stream before using it for filtering (`#81 <https://github.com/ros2/rmw_connextdds/issues/81>`_)
* Contributors: Andrea Sorbini

0.10.0 (2022-03-28)
-------------------
* Add support for user-specified content filters (`#68 <https://github.com/ros2/rmw_connextdds/issues/68>`_)
* add stub for content filtered topic (`#77 <https://github.com/ros2/rmw_connextdds/issues/77>`_)
* Add sequence numbers to message info structure (`#74 <https://github.com/ros2/rmw_connextdds/issues/74>`_)
* Contributors: Andrea Sorbini, Chen Lihui, Ivan Santiago Paunovic

0.9.0 (2022-03-01)
------------------
* Add rmw listener apis (`#44 <https://github.com/rticommunity/rmw_connextdds/issues/44>`_)
* Contributors: iRobot ROS

0.8.3 (2022-02-10)
------------------

0.8.2 (2022-01-14)
------------------
* Fix cpplint errors (`#69 <https://github.com/ros2/rmw_connextdds/issues/69>`_)
* Contributors: Jacob Perron

0.8.1 (2021-11-19)
------------------
* Add client/service QoS getters. (`#67 <https://github.com/rticommunity/rmw_connextdds/issues/67>`_)
* Contributors: mauropasse

0.8.0 (2021-09-15)
------------------
* Update rmw_context_impl_t definition (`#65 <https://github.com/ros2/rmw_connextdds/issues/65>`_)
* Use the new rmw_dds_common::get_security_files API (`#61 <https://github.com/ros2/rmw_connextdds/issues/61>`_)
* Contributors: Chris Lalancette, Michel Hidalgo

0.7.0 (2021-06-04)
------------------
* Add rmw_publisher_wait_for_all_acked support. (`#20 <https://github.com/rticommunity/rmw_connextdds/issues/20>`_)
* Support extended signature for `message_type_support_callbacks_t::max_serialized_size()` from `rosidl_typesupport_fastrtps_cpp`. (`#14 <https://github.com/rticommunity/rmw_connextdds/issues/14>`_)
* Update includes after rcutils/get_env.h deprecation. (`#55 <https://github.com/rticommunity/rmw_connextdds/issues/55>`_)
* Always modify UserObjectQosPolicy regardless of override policy. (`#53 <https://github.com/rticommunity/rmw_connextdds/issues/53>`_)
* Improved conversion of time values between ROS and DDS formats. (`#43 <https://github.com/rticommunity/rmw_connextdds/issues/43>`_)
* Allow sharing DomainParticipant with C++ applications. (`#25 <https://github.com/rticommunity/rmw_connextdds/issues/25>`_)
* Add environment variable to control override of DomainParticipantQos. (`#41 <https://github.com/rticommunity/rmw_connextdds/issues/41>`_)
* Contributors: Andrea Sorbini, Barry Xu, Christophe Bedard, Miguel Company

0.6.1 (2021-04-26)
------------------
* Correctly detect empty messages (`#33 <https://github.com/rticommunity/rmw_connextdds/issues/33>`_)
* Contributors: Andrea Sorbini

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
* Remove superfluous header inclusion
* Remove conflicting linkage
* Further remove feature-based exclusion
* Remove feature-based exclusion
* Uncrustify
* Refactor common API
* Include required headers if feature is enabled
* Add conditional compilation support
* Prefer more generic file name
* Restrict unique flow endpoint check to versions beyond Foxy
* Indicate missing support for unique network flows
* Update branch `master` to support Rolling only (`#15 <https://github.com/rticommunity/rmw_connextdds/issues/15>`_)
* Contributors: Ananya Muddukrishna, Andrea Sorbini, William Woodall

0.4.0 (2021-03-25)
------------------
* Add ability to override of endpoint qos settings based on topic name (Pro).
* Optimize QoS for reliable large data (Pro).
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

0.2.0 (2021-03-10)
------------------

0.1.1 (2021-03-10)
------------------
* Don't log an error on WaitSet::wait() timeout.

0.1.0 (2021-03-10)
------------------
* Initial release.
