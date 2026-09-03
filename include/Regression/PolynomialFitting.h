#ifndef POLYNOMIAL_FITTING_H
#define POLYNOMIAL_FITTING_H

#include <Eigen/Core>

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

class PolynomialFitting
{
public:
  PolynomialFitting() = default;

  void train(
    const Eigen::MatrixXd & input_train,
    const Eigen::MatrixXd & output_train);
  double computeOutput(const Eigen::MatrixXd & input, int output_index) const;
  void createFromString(const std::string & polynomial);
  std::string getPolynomialEquation(
    std::vector<double> & coefficients,
    std::vector<int> & order_x,
    std::vector<int> & order_y) const;

private:
  struct PolyElement
  {
    std::vector<std::size_t> input_indices;
    std::vector<int> powers;
    double coefficient{0.0};
  };

  double computeComponentValue(
    std::size_t element_index,
    const Eigen::MatrixXd & sample) const;
  static void extractInputAndPower(
    const std::string & atom,
    std::size_t & input_index,
    int & power);

  Eigen::MatrixXd coefficients_;
  std::vector<std::pair<std::string, PolyElement>> polynomial_;
};

#endif
