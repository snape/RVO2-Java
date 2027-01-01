# -*- mode: cmake; -*-
# vi: set ft=cmake:

#
# rvo/src/test/java/CMakeLists.txt
# RVO2 Library Java
#
# SPDX-FileCopyrightText: 2008 University of North Carolina at Chapel Hill
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Please send all bug reports to <geom@cs.unc.edu>.
#
# The authors may be contacted via:
#
# Jur van den Berg, Stephen J. Guy, Jamie Snape, Ming C. Lin, Dinesh Manocha
# Dept. of Computer Science
# 201 S. Columbia St.
# Frederick P. Brooks, Jr. Computer Science Bldg.
# Chapel Hill, N.C. 27599-3175
# United States of America
#
# <https://gamma.cs.unc.edu/RVO2/>
#

if(NOT RVOJava_JUNIT_CONSOLE_JAR_FILE)
  include(FetchContent)

  FetchContent_Declare(
    org_junit_platform_console_standalone
    DOWNLOAD_NO_EXTRACT ON
    URL
      https://repo1.maven.org/maven2/org/junit/platform/junit-platform-console-standalone/1.12.2/junit-platform-console-standalone-1.12.2.jar
      https://maven-central.storage-download.googleapis.com/maven2/org/junit/platform/junit-platform-console-standalone/1.12.2/junit-platform-console-standalone-1.12.2.jar
    URL_HASH
      SHA256=329bd10288875a74d04c9ca6b7c9889c265ddf87b21a9ea42a7f7392f391472a
  )

  FetchContent_MakeAvailable(org_junit_platform_console_standalone)

  find_jar(
    RVOJava_JUNIT_CONSOLE_JAR_FILE
    NAMES junit-platform-console-standalone
    PATHS "${org_junit_platform_console_standalone_SOURCE_DIR}"
    VERSIONS 1.12.2
  )

  if(RVOJava_JUNIT_CONSOLE_JAR_FILE)
    mark_as_advanced(RVOJava_JUNIT_CONSOLE_JAR_FILE)
  else()
    message(FATAL_ERROR "Could NOT find junit-platform-console-standalone JAR")
  endif()
endif()

add_jar(
  RVOJavaTests
  SOURCES
    ${RVOJava_JAR_CLASSES_PREFIX}/AvoidanceTest.java
    ${RVOJava_JAR_CLASSES_PREFIX}/EdgeCaseTest.java
    ${RVOJava_JAR_CLASSES_PREFIX}/ObstacleTest.java
    ${RVOJava_JAR_CLASSES_PREFIX}/SimulatorTest.java
  INCLUDE_JARS RVOJava "${RVOJava_JUNIT_CONSOLE_JAR_FILE}"
  OUTPUT_NAME rvo-tests
)

get_target_property(RVOJava_RVOJava_JAR_FILE RVOJava JAR_FILE)
get_target_property(RVOJava_RVOJavaTests_JAR_FILE RVOJavaTests JAR_FILE)

set(
  RVOJava_TEST_CLASSPATH
  "${RVOJava_RVOJavaTests_JAR_FILE}:${RVOJava_RVOJava_JAR_FILE}:${CMAKE_JAVA_TARGET_OUTPUT_DIR}/${RVOJava_COMMONS_MATH3_JAR_FILE_NAME}"
)

if(WIN32)
  string(REPLACE ":" ";" RVOJava_TEST_CLASSPATH "${RVOJava_TEST_CLASSPATH}")
endif()

foreach(test_name AvoidanceTest EdgeCaseTest ObstacleTest SimulatorTest)
  add_test(
    NAME "RVOJava${test_name}"
    COMMAND
      "${Java_JAVA_EXECUTABLE}" -jar "${RVOJava_JUNIT_CONSOLE_JAR_FILE}" execute
      --class-path "${RVOJava_TEST_CLASSPATH}" --select-class
      "${RVOJava_PACKAGE_NAME}.${test_name}"
  )
  set_tests_properties("RVOJava${test_name}" PROPERTIES LABELS unit TIMEOUT 60)
endforeach()
