#pragma once

#include "glsl_lexer_keywords.h"
#include "source_file.h"
#include <optional>
#include <string>
#include <vector>

enum TokenType{
    KEYWORD,
    KEYCHAR,
    KEYTYPE,
    NUMBER,
    WORD
};

class Token{
public:
    Token(const std::string& word, const TokenType& tokenType);

    TokenType GetType() const { return tokenType; }
    std::string GetValue() const{ return value; }


    static std::optional<KeyWord> IsKeyWord(const std::string& word);
    static std::optional<KeyType> IsKeyType(const std::string& word);
    static std::optional<KeyChar> IsKeyChar(const char& c);

private:
    std::string value;
    TokenType tokenType;
};


class GlslLexer{
public:
    GlslLexer();

    std::vector<Token> Analyze(const SourceFile& srcFile);
    
};