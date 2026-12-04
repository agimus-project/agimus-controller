#pragma once

// CHECK_THROWS_CONTAINING(statement, Exception, text): `statement` throws an
// `Exception` whose what() contains `text`. doctest::Contains needs doctest
// >= 2.4.9, and Ubuntu 22.04 (ROS 2 Humble) ships 2.4.8.

#include <doctest/doctest.h>

#include <string>

#define CHECK_THROWS_CONTAINING(statement, Exception, text)                    \
  do {                                                                         \
    try {                                                                      \
      static_cast<void>(statement);                                            \
      FAIL_CHECK("no exception thrown by: " #statement);                       \
    } catch (const Exception& e) {                                             \
      const std::string what = e.what();                                       \
      CHECK_MESSAGE(what.find(text) != std::string::npos,                      \
                    "\"" << what << "\" does not contain \"" << text << "\""); \
    } catch (...) {                                                            \
      FAIL_CHECK("wrong exception type thrown by: " #statement);               \
    }                                                                          \
  } while (false)
