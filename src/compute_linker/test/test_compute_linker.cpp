#include "compute_linker.h"
#include "dispatch_config.h"
#include "logging.h"
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>


class ComputeLinkerTest : public ::testing::Test{
public:

    std::unique_ptr<ComputeLinker> linker;

protected:
    void SetUp() override{
        linker = std::make_unique<ComputeLinker>();


    }

    void TearDown() override{
        

    }

};

TEST_F(ComputeLinkerTest, LoadsSharedMathDependencies){
    const auto& sharedMathDeps = linker->GetLoadedSharedMathDependencies();

    std::unordered_map<std::string, bool> expectedSharedMathDependencies = {
        {"gravity_derivative", false},
        {"inerta_derivative", false},
        {"spring_derivative", false},
        {"ground_field_derivative", false},

        {"inerta_hessian", false},
        {"ground_field_hessian", false},
        {"spring_hessian", false},
        {"hash", false},
    };


    for(const auto& fun : sharedMathDeps.functionDependencies){
        for(const auto& [funName, funFound] : expectedSharedMathDependencies){
            if(funName == fun.GetFunctionName()){
                expectedSharedMathDependencies[funName] = true;
                break;
            }
        }
    }

    for(const auto& [funName, isFound] : expectedSharedMathDependencies){
        ASSERT_TRUE(isFound) << "Function " << funName << " not found by compute linker in shared math";
    }


}

TEST_F(ComputeLinkerTest, TestDependencies)
{
    std::string shaderCode = R"(
        #version 430

        layout(local_size_x = 64) in;

        uniform uint numElements;

        layout(std430, binding = 0) buffer VecIn
        {
            dvec3 din[];
        };

        layout(std430, binding = 1) buffer VecOut
        {
            dvec3 dout[];
        };

        void main(){

            uint idx = gl_GlobalInvocationID.x;

            if(idx >= numElements){
                return;
            }

            dvec3 inD = din[idx];
            double i = double(idx);

            dvec3 o = TestTokenDvec3(inD, i);

            dout[idx] = o;
        }
    )";

    const auto deps = linker->SearchDependencies(shaderCode);

    // ------------------------------------------------------------
    // Struct dependencies
    // ------------------------------------------------------------

    EXPECT_TRUE(deps.structDependencies.empty());


    // ------------------------------------------------------------
    // Function dependencies
    // ------------------------------------------------------------

    ASSERT_EQ(deps.functionDependencies.size(), 1);

    const auto& function = deps.functionDependencies[0];

    EXPECT_EQ(function.GetFunctionName(), "TestTokenDvec3");
    EXPECT_EQ(function.GetArguments().size(), 2);


    // ------------------------------------------------------------
    // Function arguments
    // ------------------------------------------------------------

    ASSERT_EQ(function.GetArguments().size(), 2);

    EXPECT_EQ(function.GetArguments()[0].varType, "dvec3");
    EXPECT_EQ(function.GetArguments()[1].varType, "double");


    // ------------------------------------------------------------
    // Return type
    // ------------------------------------------------------------

    EXPECT_EQ(function.GetReturnType().varType, "dvec3");
}


TEST_F(ComputeLinkerTest, FindsMultipleDependencies)
{
    std::string shaderCode = R"(
        #version 430

        void main()
        {
            dvec3 s0;
            dvec3 s1;
            dvec3 gravity;

            double mass = 1.0;
            double restLength = 1.0;
            double springStiffness = 100.0;

            double gravityEnergy =
                gravity_potential(s0, gravity, mass);

            dvec3x2 derivative =
                spring_derivative(s0, s1, restLength, springStiffness);

            dmat3 hessian =
                inerta_hessian(mass);

            double springEnergy =
                spring_potential(s0, s1, restLength, springStiffness);
        }
    )";

    const auto deps = linker->SearchDependencies(shaderCode);

    auto hasFunction = [&](const std::string& name)
    {
        for(const auto& dependency : deps.functionDependencies){
            if(dependency.GetFunctionName() == name)
                return true;
        }

        return false;
    };

    auto hasStruct = [&](const std::string& name)
    {
        for(const auto& dependency : deps.structDependencies){
            if(dependency.GetTypeName() == name)
                return true;
        }

        return false;
    };

    for(const auto& dep : deps.functionDependencies){
        std::cout << dep.GetFunctionName() << dep.GetBody() << std::endl;
    }

    // Four functions should be found.
    EXPECT_EQ(deps.functionDependencies.size(), 5);

    EXPECT_TRUE(hasFunction("gravity_potential"));
    EXPECT_TRUE(hasFunction("spring_derivative"));
    EXPECT_TRUE(hasFunction("inerta_hessian"));
    EXPECT_TRUE(hasFunction("spring_potential"));
    EXPECT_TRUE(hasFunction("absd"));


    // Only custom types should become struct dependencies.
    //
    // dvec3 and double are GLSL key types and must be ignored.
    EXPECT_EQ(deps.structDependencies.size(), 1);

    EXPECT_TRUE(hasStruct("dvec3x2"));
}

TEST_F(ComputeLinkerTest, LinksCustomDependency)
{
    std::string shaderCode = R"(
        #version 430

        void main()
        {
            dvec3 value;
            double weight;

            LinkerTestStruct result =
                linker_test_function(value, weight);
        }
    )";


    // ------------------------------------------------------------
    // Find dependencies
    // ------------------------------------------------------------

    const auto deps = linker->SearchDependencies(shaderCode);

    ASSERT_EQ(deps.functionDependencies.size(), 1);
    ASSERT_EQ(deps.structDependencies.size(), 1);

    EXPECT_EQ(
        deps.functionDependencies[0].GetFunctionName(),
        "linker_test_function"
    );

    EXPECT_EQ(
        deps.structDependencies[0].GetTypeName(),
        "LinkerTestStruct"
    );


    // ------------------------------------------------------------
    // Link shader
    // ------------------------------------------------------------

    ASSERT_TRUE(
        linker->LinkShader(
            &shaderCode,
            &deps
        )
    );


    // ------------------------------------------------------------
    // Verify struct was inserted
    // ------------------------------------------------------------

    EXPECT_NE(
        shaderCode.find("struct LinkerTestStruct"),
        std::string::npos
    );

    EXPECT_NE(
        shaderCode.find("dvec3 value;"),
        std::string::npos
    );

    EXPECT_NE(
        shaderCode.find("double weight;"),
        std::string::npos
    );


    // ------------------------------------------------------------
    // Verify function was inserted
    // ------------------------------------------------------------

    EXPECT_NE(
        shaderCode.find(
            "LinkerTestStruct linker_test_function"
        ),
        std::string::npos
    );


    // ------------------------------------------------------------
    // Verify ordering
    // ------------------------------------------------------------

    const std::size_t versionPos =
        shaderCode.find("#version");

    const std::size_t structPos =
        shaderCode.find("struct LinkerTestStruct");

    const std::size_t functionPos =
        shaderCode.find(
            "LinkerTestStruct linker_test_function"
        );

    const std::size_t mainPos =
        shaderCode.find("void main");

    ASSERT_NE(versionPos, std::string::npos);
    ASSERT_NE(structPos, std::string::npos);
    ASSERT_NE(functionPos, std::string::npos);
    ASSERT_NE(mainPos, std::string::npos);

    EXPECT_LT(versionPos, structPos);
    EXPECT_LT(structPos, functionPos);
    EXPECT_LT(functionPos, mainPos);
}

TEST_F(ComputeLinkerTest, LinksGravityGradient){
    std::string shaderCode = R"(
        #version 430

        void main()
        {
            dvec3 value;
            double weight;

            dvec3 gravityGradient = gravity_derivative(dvec3(0), dvec3(0), 0);
        }
    )";

    const auto deps = linker->SearchDependencies(shaderCode);

    ASSERT_EQ(deps.functionDependencies.size(), 1);
}

TEST_F(ComputeLinkerTest, LinksIndependentType){
    std::string shaderCode = R"(
        #version 430

        void main()
        {
            dvec3 value;
            double weight;

            idmat3 independentType;

            dmat3 groundHessian = ground_field_hessian(dvec3(0), 0, 0);
        }
    )";

    const auto deps = linker->SearchDependencies(shaderCode);

    ASSERT_EQ(deps.functionDependencies.size(), 1);
    ASSERT_EQ(deps.structDependencies.size(), 1);
}

TEST_F(ComputeLinkerTest, TestArrayType)
{
    std::string shaderCode = R"(
        #version 430

        void main()
        {
            double matElements[9];

            project_to_psd_3x3(matElements);
        }
    )";

    const auto deps = linker->SearchDependencies(shaderCode);

    const auto& funDeps = deps.functionDependencies;

    ASSERT_EQ(funDeps.size(), 1);

    ASSERT_TRUE(linker->LinkShader(&shaderCode, &deps));

    // Verify generated array parameters.
    EXPECT_NE(
        shaderCode.find("inout double A[9]"),
        std::string::npos
    );

    

    LOG_INFO() << shaderCode;

    //ASSERT_FALSE(true);
}