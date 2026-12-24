/******************************************************************************
*                              BeamAdapter plugin                             *
*                  (c) 2006 Inria, University of Lille, CNRS                  *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: see Authors.md                                                     *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#include <sofa/testing/BaseTest.h>
#include <sofa/simpleapi/SimpleApi.h>

#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>

#include <BeamAdapter/component/mapping/AdaptiveBeamMapping.h>
#include <sofa/component/statecontainer/MechanicalObject.h>

namespace beamadapter_test
{
using namespace sofa::testing;
using namespace sofa::defaulttype;
using namespace sofa::core::objectmodel;
using namespace beamadapter;

class AdaptiveBeamMapping_test : public BaseTest
{
public:
    using Mapping = AdaptiveBeamMapping<Rigid3Types, Vec3Types>;
    using MechanicalObject = sofa::component::statecontainer::MechanicalObject<Vec3Types>;

    void doSetUp() override
    {
        sofa::simpleapi::importPlugin("BeamAdapter");
        sofa::simpleapi::importPlugin(Sofa.Component.StateContainer);
        sofa::simpleapi::importPlugin(Sofa.Component.Topology.Container.Constant);
    }

    void doTearDown() override
    {
        if (m_root != nullptr)
            sofa::simulation::node::unload(m_root);
    }

    void loadScene(const std::string& scene)
    {
        m_root = sofa::simulation::SceneLoaderXML::loadFromMemory("testscene", scene.c_str());
        ASSERT_NE(m_root.get(), nullptr);
        sofa::simulation::node::initRoot(m_root.get());
    }

    /// Three beams of length 1, 2 and 3 from a mesh, and the points mapped on them
    static std::string threeBeamsScene(const std::string& points, const std::string& mappingAttributes);

    /// The mapping spreads its points over the beams
    void testPointsPerBeam();

    /// The points are given by their abscissa along the beams, then their offset across them
    void testPointsFromAbscissa();

private:
    sofa::simulation::Node::SPtr m_root = nullptr;
};


std::string AdaptiveBeamMapping_test::threeBeamsScene(const std::string& points, const std::string& mappingAttributes)
{
    return
        "<?xml version='1.0'?>"
        "<Node name='Root' gravity='0 0 0' dt='0.01'>                                                                   "
        "   <MeshTopology name='mesh' edges='0 1  1 2  2 3'/>                                                           "
        "   <MechanicalObject name='frames' template='Rigid3d' position='0 0 0 0 0 0 1  1 0 0 0 0 0 1                   "
        "                                                                3 0 0 0 0 0 1  6 0 0 0 0 0 1'/>                "
        "   <BeamInterpolation name='interpolation' radius='0.1'/>                                                      "
        "   <Node name='Mapped'>                                                                                        "
        "       <MechanicalObject name='points' template='Vec3d' position='" + points + "'/>                            "
        "       <AdaptiveBeamMapping name='mapping' interpolation='@../interpolation' input='@../frames' output='@points'"
        "           " + mappingAttributes + "/>                                                                         "
        "   </Node>                                                                                                     "
        "</Node>                                                                                                        ";
}


void AdaptiveBeamMapping_test::testPointsPerBeam()
{
    loadScene(threeBeamsScene("0 0 0", "nbPointsPerBeam='2'"));

    const Mapping* mapping = m_root->get<Mapping>(BaseContext::SearchDown);
    ASSERT_NE(mapping, nullptr);
    const MechanicalObject* points = m_root->get<MechanicalObject>(BaseContext::SearchDown);
    ASSERT_NE(points, nullptr);

    // both extremities and the middle of each beam
    const std::vector<SReal> expected { 0, 0.5, 1, 2, 3, 4.5, 6 };

    const auto& curvAbs = mapping->d_segmentsCurvAbs.getValue();
    ASSERT_EQ(curvAbs.size(), expected.size());
    const auto positions = points->readPositions();
    ASSERT_EQ(positions.size(), expected.size());

    for (std::size_t i = 0; i < expected.size(); ++i)
    {
        EXPECT_NEAR(curvAbs[i], expected[i], 1e-10) << "point " << i;
        EXPECT_NEAR(positions[i][0], expected[i], 1e-10) << "point " << i;
    }
}


void AdaptiveBeamMapping_test::testPointsFromAbscissa()
{
    loadScene(threeBeamsScene("0.5 0 0  1.5 0.1 0  2.5 0 0.2  4 -0.1 0  5.5 0 0", ""));

    const MechanicalObject* points = m_root->get<MechanicalObject>(BaseContext::SearchDown);
    ASSERT_NE(points, nullptr);

    // the beams are straight along x: the points stay where they are
    const std::vector<sofa::type::Vec3> expected { {0.5, 0, 0}, {1.5, 0.1, 0}, {2.5, 0, 0.2}, {4, -0.1, 0}, {5.5, 0, 0} };
    const auto positions = points->readPositions();
    ASSERT_EQ(positions.size(), expected.size());

    for (std::size_t i = 0; i < expected.size(); ++i)
        EXPECT_LT((positions[i] - expected[i]).norm(), 1e-10) << "point " << i << ": " << positions[i];
}


TEST_F(AdaptiveBeamMapping_test, testPointsPerBeam)
{
    testPointsPerBeam();
}

TEST_F(AdaptiveBeamMapping_test, testPointsFromAbscissa)
{
    testPointsFromAbscissa();
}

} // namespace beamadapter_test
