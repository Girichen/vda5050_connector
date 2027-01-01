/*
 * Copyright 2022 Technical University of Munich, Chair of Materials Handling,
 * Material Flow, Logistics – All Rights Reserved
 *
 * You may use, distribute and modify this code under the terms of the 3-clause
 * BSD license. You should have received a copy of that license with this file.
 * If not, please write to {kontakt.fml@ed.tum.de}.
 */

#include <gtest/gtest.h>
#include <map>
#include <string>
#include "ros/ros.h"
#include "vda5050_connector/vda5050node.h"

TEST(VDA5050Node, GetParameter) {
  ros::NodeHandle nh;
  std::string paramName = "test_param";
  std::string paramValue = "test_value";
  nh.setParam(paramName, paramValue);
  VDA5050Node node;
  EXPECT_EQ(node.GetParameter(paramName), paramValue);
  EXPECT_EQ(node.GetParameter("not_" + paramName), "");
}

TEST(VDA5050Node, ReadTopicParams) {
  std::string prefix = "/test_node/topics_publish";
  std::string key = prefix + "/test_pub";
  std::string value = "publisher_topic";
  ros::NodeHandle nh;
  nh.setParam(key, value);
  VDA5050Node node;
  std::map<std::string, std::string> params = node.ReadTopicParams(&nh, prefix);
  ASSERT_NE(params.find(key), params.end());
  EXPECT_EQ(params[key], value);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "tester");
  return RUN_ALL_TESTS();
}
