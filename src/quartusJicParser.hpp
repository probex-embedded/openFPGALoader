// SPDX-License-Identifier: Apache-2.0
#ifndef SRC_QUARTUSJICPARSER_HPP_
#define SRC_QUARTUSJICPARSER_HPP_

#include "configBitstreamParser.hpp"

class QuartusJicParser : public ConfigBitstreamParser {
 public:
	enum class Model { Ep4ce22, De10Nano, Cyclone10Gx };
	QuartusJicParser(const std::string &filename, Model model);
	int parse() override;

 private:
	Model _model;
};

#endif // SRC_QUARTUSJICPARSER_HPP_
