#include <gtest/gtest.h>

#include "fr_client_library/robot_model.hpp"
#include "fr_client_library/software_version.hpp"

using namespace fr_client_library;

TEST(SoftwareVersionTest, ParsesValidStringsAndIgnoresBuildSuffix)
{
  const auto v1 = parseSoftwareVersion("v3.8.4");
  ASSERT_TRUE(v1.has_value());
  EXPECT_EQ(*v1, (SoftwareVersion{3, 8, 4}));
  EXPECT_EQ(toString(*v1), "3.8.4");

  const auto v2 = parseSoftwareVersion("V3.8.3");
  ASSERT_TRUE(v2.has_value());
  EXPECT_EQ(*v2, (SoftwareVersion{3, 8, 3}));

  const auto v3 = parseSoftwareVersion("3.8.4.2");
  ASSERT_TRUE(v3.has_value());
  EXPECT_EQ(*v3, (SoftwareVersion{3, 8, 4}));

  const auto v4 = parseSoftwareVersion("v3.8.4.2.1");
  ASSERT_TRUE(v4.has_value());
  EXPECT_EQ(*v4, (SoftwareVersion{3, 8, 4}));
}

TEST(SoftwareVersionTest, RejectsInvalidStrings)
{
  EXPECT_FALSE(parseSoftwareVersion("").has_value());
  EXPECT_FALSE(parseSoftwareVersion("3.8").has_value());
  EXPECT_FALSE(parseSoftwareVersion("v3.8.4-rc1").has_value());
  EXPECT_FALSE(parseSoftwareVersion("V3.8.8-LA").has_value());
  EXPECT_FALSE(parseSoftwareVersion("3.8.4.").has_value());
  EXPECT_FALSE(parseSoftwareVersion("3.-1.4").has_value());
}

TEST(SoftwareVersionTest, VerifiedWhitelistMatches383And384Only)
{
  EXPECT_TRUE(isVerifiedVersion({3, 8, 3}));
  EXPECT_TRUE(isVerifiedVersion({3, 8, 4}));
  EXPECT_EQ(kTargetVersion, (SoftwareVersion{3, 8, 4}));
  EXPECT_FALSE(isVerifiedVersion({3, 8, 2}));
  EXPECT_FALSE(isVerifiedVersion({3, 8, 5}));
  EXPECT_FALSE(isVerifiedVersion({3, 9, 4}));
}

TEST(RobotModelTest, MapsAllKnownModelsAndRejectsUnknown)
{
  EXPECT_STREQ(descriptionModelFor("FR3-V1-000(V5.0)"), "fairino3_v5");
  EXPECT_STREQ(descriptionModelFor("FR5-V1-001(V5.0)"), "fairino5_v5");
  EXPECT_STREQ(descriptionModelFor("FR10-V1-000(V5.0)"), "fairino10_v5");
  EXPECT_STREQ(descriptionModelFor("FR3-V1-001(V6.0)"), "fairino3_v6");
  EXPECT_STREQ(descriptionModelFor("FR5-V1-002(V6.0)"), "fairino5_v6");
  EXPECT_STREQ(descriptionModelFor("FR10-V1-001(V6.0)"), "fairino10_v6");
  EXPECT_STREQ(descriptionModelFor("FR16-V1-001(V6.0)"), "fairino16_v6");
  EXPECT_STREQ(descriptionModelFor("FR20-V1-001(V6.0)"), "fairino20_v6");
  EXPECT_STREQ(descriptionModelFor("FR30-V1-001(V6.0)"), "fairino30_v6");
  EXPECT_STREQ(descriptionModelFor("FRCustom(7)-V1-001(FR3-WML)"), "fr3wml");
  EXPECT_STREQ(descriptionModelFor("FRCustom(7)-V1-001(FR3-WMS)"), "fr3wms");
  EXPECT_STREQ(descriptionModelFor("FRCustom(8)-V1-001(FR5WM)"), "fr5wm");
  EXPECT_STREQ(descriptionModelFor("FRCustom(9)-V1-001(FR3MT)"), "fairino3_mt_v6");

  EXPECT_EQ(descriptionModelFor(""), nullptr);
  EXPECT_EQ(descriptionModelFor("FR5-V1-000(V4.0)"), nullptr);
  EXPECT_EQ(descriptionModelFor("FR5-V1-002(V6.0 Mirror)"), nullptr);
}
