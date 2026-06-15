#include <iostream>

#include "se2.hpp"
#include "data_generator.hpp"
#include "optimizer.hpp"

int main()
{
    //--------------------------------------------------
    // Generate Dataset
    //--------------------------------------------------

    Dataset dataset =
        DataGenerator::Generate(
            GeneratorConfig());

    std::cout
        << "Generated "
        << dataset.motion_pairs.size()
        << " motion pairs"
        << std::endl;

    //--------------------------------------------------
    // Optimize
    //--------------------------------------------------

    Optimizer optimizer;

    OptimizationResult result =
        optimizer.Solve(
            dataset.motion_pairs);

    //--------------------------------------------------
    // Ground Truth
    //--------------------------------------------------

    Eigen::Vector3d gt =
        LogSE2(dataset.X_gt);

    //--------------------------------------------------
    // Print
    //--------------------------------------------------

    std::cout << "\n========== RESULT ==========\n";

    std::cout
        << "GT : "
        << gt.transpose()
        << std::endl;

    std::cout
        << "EST: "
        << result.extrinsic.transpose()
        << std::endl;

    Eigen::Vector3d error =
        result.extrinsic - gt;

    error(2) =
        NormalizeAngle(error(2));

    std::cout
        << "ERR: "
        << error.transpose()
        << std::endl;

    return 0;
}