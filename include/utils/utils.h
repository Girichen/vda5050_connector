#pragma once

#include <ros/ros.h>
#include <string>
#include "boost/date_time/posix_time/posix_time.hpp"
#include "vda5050_msgs/Error.h"

namespace connector_utils {

/**
 *
 * This is a header file that includes all utility functions used by the daemons.
 *
 */

/**
 * Check if a value is in given boundaries. If not, a warning is raised.
 *
 * @param lowerRange  Lower limit of the variable.
 * @param upperRange  Upper limit of the variable.
 * @param value       Value to be checked.
 */
bool CheckRange(double lowerRange, double upperRange, double value);

/**
 * Checks if the second topic is a child topic of the first topic.
 *
 * @param str1  Name of the first topic.
 * @param str2  Name of the topic that might be a child topic of the other
 *              topic.
 */
bool CheckParamIncludes(std::string str1, std::string str2);

/**
 * Create a timestamp string of the current instant.
 *
 * @return	ISO 8601 Formatted timestamp.
 */
std::string GetISOCurrentTimestamp();

vda5050_msgs::Error CreateVDAError(const std::string& error_type, const std::string& error_desc,
    const std::string& error_level,
    const std::vector<std::pair<std::string, std::string>>& error_refs = {});

vda5050_msgs::Error CreateWarningError(const std::string& error_type, const std::string& error_desc,
    const std::vector<std::pair<std::string, std::string>>& error_refs = {});

vda5050_msgs::Error CreateFatalError(const std::string& error_type, const std::string& error_desc,
    const std::vector<std::pair<std::string, std::string>>& error_refs = {});

/**
 * Check if a VDA 5050 blockingType string is valid (NONE, SOFT, HARD).
 */
bool IsValidBlockingType(const std::string& blocking_type);

/**
 * Check if a VDA 5050 actionStatus string is valid.
 */
bool IsValidActionStatus(const std::string& status);

/**
 * Check if a VDA 5050 actionStatus is terminal (FINISHED or FAILED).
 */
bool IsTerminalActionStatus(const std::string& status);

/**
 * Check if a VDA 5050 safetyState.eStop string is valid.
 */
bool IsValidEStop(const std::string& e_stop);
}  // namespace connector_utils