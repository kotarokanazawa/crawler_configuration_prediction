#include "Regression/PolynomialFitting.h"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>
#include <stdexcept>

void PolynomialFitting::train(
  const Eigen::MatrixXd & input_train,
  const Eigen::MatrixXd & output_train)
{
  if (polynomial_.empty()) {
    throw std::runtime_error("Polynomial structure is empty.");
  }

  Eigen::MatrixXd design(input_train.rows(), polynomial_.size());
  for (Eigen::Index row = 0; row < input_train.rows(); ++row) {
    const Eigen::MatrixXd sample = input_train.row(row);
    for (std::size_t column = 0; column < polynomial_.size(); ++column) {
      design(row, static_cast<Eigen::Index>(column)) =
        computeComponentValue(column, sample);
    }
  }

  const Eigen::MatrixXd normal_matrix = design.transpose() * design;
  const Eigen::MatrixXd normal_rhs = design.transpose() * output_train;
  Eigen::LDLT<Eigen::MatrixXd> solver(normal_matrix);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("Failed to decompose polynomial normal equation.");
  }
  coefficients_ = solver.solve(normal_rhs);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("Failed to solve polynomial normal equation.");
  }
  for (std::size_t index = 0; index < polynomial_.size(); ++index) {
    polynomial_[index].second.coefficient =
      coefficients_(static_cast<Eigen::Index>(index), 0);
  }
}

double PolynomialFitting::computeOutput(
  const Eigen::MatrixXd & input,
  int output_index) const
{
  std::vector<double> components(polynomial_.size(), 0.0);
  for (std::size_t index = 0; index < polynomial_.size(); ++index) {
    components[index] =
      coefficients_(static_cast<Eigen::Index>(index), output_index) *
      computeComponentValue(index, input);
  }
  return std::accumulate(components.begin(), components.end(), 0.0);
}

void PolynomialFitting::createFromString(const std::string & polynomial)
{
  std::string normalized = polynomial;
  std::replace(normalized.begin(), normalized.end(), '+', ' ');

  std::stringstream terms_stream(normalized);
  std::vector<std::string> terms;
  std::string term;
  while (terms_stream >> term) {
    terms.push_back(term);
  }

  polynomial_.clear();
  polynomial_.resize(terms.size());

  for (std::size_t term_index = 0; term_index < terms.size(); ++term_index) {
    std::string expanded = terms[term_index];
    std::replace(expanded.begin(), expanded.end(), '*', ' ');

    std::stringstream atoms_stream(expanded);
    std::vector<std::string> atoms;
    std::string atom;
    while (atoms_stream >> atom) {
      atoms.push_back(atom);
    }

    PolyElement element;
    element.input_indices.resize(atoms.size());
    element.powers.resize(atoms.size());
    for (std::size_t atom_index = 0; atom_index < atoms.size(); ++atom_index) {
      extractInputAndPower(
        atoms[atom_index],
        element.input_indices[atom_index],
        element.powers[atom_index]);
    }
    polynomial_[term_index] = std::make_pair(terms[term_index], element);
  }

  coefficients_ = Eigen::MatrixXd::Zero(polynomial_.size(), 1);
}

std::string PolynomialFitting::getPolynomialEquation(
  std::vector<double> & coefficients,
  std::vector<int> & order_x,
  std::vector<int> & order_y) const
{
  std::string equation = "f(x)=";
  for (std::size_t index = 0; index < polynomial_.size(); ++index) {
    const double coefficient = polynomial_[index].second.coefficient;
    coefficients.push_back(coefficient);

    int x_power = 0;
    int y_power = 0;
    equation += std::to_string(coefficient) + "*" + polynomial_[index].first;
    for (std::size_t atom = 0;
      atom < polynomial_[index].second.input_indices.size(); ++atom)
    {
      const std::size_t input = polynomial_[index].second.input_indices[atom];
      const int power = polynomial_[index].second.powers[atom];
      if (input == 0) {
        x_power = power;
      } else if (input == 1) {
        y_power = power;
      }
    }

    order_x.push_back(x_power);
    order_y.push_back(y_power);
    if (index + 1 < polynomial_.size()) {
      equation += " + ";
    }
  }
  return equation;
}

double PolynomialFitting::computeComponentValue(
  std::size_t element_index,
  const Eigen::MatrixXd & sample) const
{
  double component = 1.0;
  const auto & element = polynomial_[element_index].second;
  for (std::size_t atom = 0; atom < element.input_indices.size(); ++atom) {
    component *= std::pow(
      sample(0, static_cast<Eigen::Index>(element.input_indices[atom])),
      element.powers[atom]);
  }
  return component;
}

void PolynomialFitting::extractInputAndPower(
  const std::string & atom,
  std::size_t & input_index,
  int & power)
{
  std::string normalized = atom;
  normalized.erase(
    std::remove(normalized.begin(), normalized.end(), 'x'), normalized.end());
  normalized.erase(
    std::remove(normalized.begin(), normalized.end(), '_'), normalized.end());
  std::replace(normalized.begin(), normalized.end(), '^', ' ');

  std::stringstream stream(normalized);
  if (!(stream >> input_index >> power)) {
    throw std::runtime_error("Invalid polynomial term: " + atom);
  }
}
