#include "glsl_lexer.h"
#include "glsl_lexer_keywords.h"
#include <optional>
#include <vector>

GlslLexer::GlslLexer(){

}

std::vector<Token> GlslLexer::Analyze(const SourceFile& srcFile){
    const auto& sourceText = srcFile.GetFileContent();

    int cIdx = 0;

    std::vector<Token> tokens;

    while(cIdx < sourceText.size()){

        char c = sourceText[cIdx];

        // Whitespace
        if (std::isspace(static_cast<unsigned char>(c)))
        {
            ++cIdx;
            continue;
        }

        // Single-line comment
        if (c == '/' && cIdx + 1 < sourceText.size() && sourceText[cIdx + 1] == '/')
        {
            cIdx += 2;
            while (cIdx < sourceText.size() && sourceText[cIdx] != '\n')
                ++cIdx;

            continue;
        }

        // Multi-line comment
        if (c == '/' && cIdx + 1 < sourceText.size() && sourceText[cIdx + 1] == '*')
        {
            cIdx += 2;

            while (cIdx + 1 < sourceText.size() &&
                   !(sourceText[cIdx] == '*' && sourceText[cIdx + 1] == '/'))
            {
                ++cIdx;
            }

            cIdx += 2;
            continue;
        }

        // Word / identifier
        if (std::isalpha(static_cast<unsigned char>(c)) || c == '_')
        {
            size_t start = cIdx++;

            while (cIdx < sourceText.size() &&
                   (std::isalnum(static_cast<unsigned char>(sourceText[cIdx])) ||
                    sourceText[cIdx] == '_' || sourceText[cIdx] == '.'))
            {
                ++cIdx;
            }

            std::string word = sourceText.substr(start, cIdx - start);

            if (auto keyword = Token::IsKeyWord(word))
            {
                tokens.emplace_back(word, TokenType::KEYWORD);
            }
            else if (auto type = Token::IsKeyType(word))
            {
                tokens.emplace_back(word, TokenType::KEYTYPE);
            }
            else
            {
                tokens.emplace_back(word, TokenType::WORD);
            }

            continue;
        }

        // Number
        if (std::isdigit(static_cast<unsigned char>(c)) ||
            (c == '.' &&
             cIdx + 1 < sourceText.size() &&
             std::isdigit(static_cast<unsigned char>(sourceText[cIdx + 1]))))
        {
            size_t start = cIdx++;

            while (cIdx < sourceText.size())
            {
                char n = sourceText[cIdx];

                if (std::isdigit(static_cast<unsigned char>(n)) ||
                    n == '.' || n == 'e' || n == 'E' ||
                    n == '+' || n == '-')
                {
                    ++cIdx;
                }
                else
                {
                    break;
                }
            }

            tokens.emplace_back(
                sourceText.substr(start, cIdx - start),
                TokenType::NUMBER
            );

            continue;
        }

        // Single-character token
        if (auto keyChar = Token::IsKeyChar(c))
        {
            tokens.emplace_back(
                std::string(1, c),
                TokenType::KEYCHAR
            );

            ++cIdx;
            continue;
        }

        // Unknown character
        ++cIdx;


    }

    return tokens;
}


Token::Token(const std::string& word, const TokenType& tokenType){
    this->value = word;
    this->tokenType = tokenType;
}

std::optional<KeyWord> Token::IsKeyWord(const std::string& word){
    const auto& keyword = keywordMap.find(word);
    if(keyword != keywordMap.end()){
        return keyword->second;
    }

    return std::nullopt;
}

std::optional<KeyType> Token::IsKeyType(const std::string& word){
    const auto& keytype = keytypeMap.find(word);
    if(keytype != keytypeMap.end()){
        return keytype->second;
    }

    return std::nullopt;
}

std::optional<KeyChar> Token::IsKeyChar(const char& c){
    const auto& keychar = keycharMap.find(c);
    if(keychar != keycharMap.end()){
        return keychar->second;
    }

    return std::nullopt;
}