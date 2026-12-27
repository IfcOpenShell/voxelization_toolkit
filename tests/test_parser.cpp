#define BOOST_SPIRIT_DEBUG

#include "../voxec.h"
#include "../factory.h"

#include <gtest/gtest.h>

#include <fstream>

#ifdef WIN32
#define DIRSEP "\\"
#else
#define DIRSEP "/"
#endif

TEST(Voxelfile, Parser) {
	const std::string input_filename = ".." DIRSEP "tests" DIRSEP "fixtures" DIRSEP "voxelfile3.txt";

	std::ifstream ifs(input_filename.c_str(), std::ios::binary);
	ifs.seekg(0, ifs.end);
	size_t size = ifs.tellg();
	ifs.seekg(0, ifs.beg);
	ifs >> std::noskipws;

	boost::spirit::istream_iterator first(ifs), last;
	auto f = first;

	voxelfile_parser<decltype(first)> parser;
	
	std::vector<statement_or_function_def> tree;
	phrase_parse(first, last, parser, blank, tree);

	ASSERT_EQ(std::distance(f, first), size);

	// run(tree, 0.05, 1);
}

TEST(Voxelfile, Comments) {
	const std::vector<std::string> inputs = {
		"# leading comment\nx = count(y) # trailing comment\n# final comment",
		"\n# comment\r\n\r\nx = count(y)\r\n# final comment\r\n",
		"/* leading\ncomment */ x/* assignee */=/* call */count(/* arg */y)/* end */\n/* final */",
		"x = count(y)\n# between statements\nz = count(x)\n",
		"x = count(y)\n/* between\nstatements */\nz = count(x)\n",
		"x = count(y) # /* ignored block opener\nz = count(x) /* # ignored line opener */\n",
		"function f(x) # definition\n# body\ny = count(x) /* statement */\n# result\nreturn y # return\n/* final */"
	};
	for (const auto& input : inputs) {
		SCOPED_TRACE(input);
		auto first = input.begin();
		voxelfile_parser<decltype(first)> parser;
		std::vector<statement_or_function_def> tree;
		ASSERT_TRUE(phrase_parse(first, input.end(), parser, blank, tree));
		EXPECT_EQ(first, input.end());
		ASSERT_FALSE(tree.empty());
		if (input.find("function") == 0) {
			const auto& function = boost::get<function_def_type>(tree.front());
			EXPECT_EQ(function.name(), "f");
			ASSERT_EQ(function.statements().size(), 1u);
			EXPECT_EQ(function.result_identifier(), "y");
		} else {
			const auto& statement = boost::get<statement_type>(tree.front());
			EXPECT_EQ(statement.assignee(), "x");
			EXPECT_EQ(statement.call().name(), "count");
		}
	}
}

TEST(Voxelfile, CommentsOnly) {
	for (const std::string input : {"# comment", "/* comment\n */", "\n# comment\n\n/* comment */\n"}) {
		auto first = input.begin();
		voxelfile_parser<decltype(first)> parser;
		std::vector<statement_or_function_def> tree;
		ASSERT_TRUE(phrase_parse(first, input.end(), parser, blank, tree));
		EXPECT_EQ(first, input.end());
		EXPECT_TRUE(tree.empty());
	}
}

TEST(Voxelfile, CommentMarkersInStrings) {
	const std::string input = "x = parse(\"a # literal /* comment */ file\") # comment\n";
	auto first = input.begin();
	voxelfile_parser<decltype(first)> parser;
	std::vector<statement_or_function_def> tree;
	ASSERT_TRUE(phrase_parse(first, input.end(), parser, blank, tree));
	ASSERT_EQ(first, input.end());
	ASSERT_EQ(tree.size(), 1u);
	const auto& args = boost::get<statement_type>(tree.front()).call().args();
	ASSERT_EQ(args.size(), 1u);
	EXPECT_EQ(boost::get<std::string>(args.front().value()), "\"a # literal /* comment */ file\"");
}

TEST(Voxelfile, UnterminatedBlockComment) {
	const std::string input = "x = count(y)\n/* unterminated\n";
	auto first = input.begin();
	voxelfile_parser<decltype(first)> parser;
	std::vector<statement_or_function_def> tree;
	phrase_parse(first, input.end(), parser, blank, tree);
	EXPECT_NE(first, input.end());
}
