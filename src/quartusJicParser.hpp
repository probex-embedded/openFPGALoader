// SPDX-License-Identifier: Apache-2.0
#ifndef SRC_QUARTUSJICPARSER_HPP_
#define SRC_QUARTUSJICPARSER_HPP_

#include "configBitstreamParser.hpp"

class QuartusJicParser : public ConfigBitstreamParser {
 public:
	enum class Model { Ep4ce22, De10Nano, DirectSpiNor };
	QuartusJicParser(const std::string &filename, Model model);
	int parse() override;
	uint32_t flashJedec() const { return _flash_jedec; }

 private:
	Model _model;
	uint32_t _flash_jedec = 0;
};

#endif // SRC_QUARTUSJICPARSER_HPP_
