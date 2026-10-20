#pragma once

#include <string_view>
#include <unordered_map>


// ============================================================
// KeyWords
// ============================================================

enum class KeyWord {
    // default operators
    DOT,
    LENGTH,
    MIN, // todo: proper type checking and function overloading
    MAX,
    RANK,
    CROSS,
    COS,
    ACOS,
    SQRT,
    FLOOR,
    LDEXP,


    // Control flow
    IF,
    ELSE,
    FOR,
    WHILE,
    DO,
    SWITCH,
    CASE,
    DEFAULT,
    BREAK,
    CONTINUE,
    RETURN,
    DISCARD,

    // Declarations / qualifiers
    CONST,
    IN,
    OUT,
    INOUT,
    UNIFORM,
    BUFFER,
    SHARED,

    // Structs
    STRUCT,

    // Layout
    LAYOUT,

    // Memory qualifiers
    COHERENT,
    VOLATILE,
    RESTRICT,
    READONLY,
    WRITEONLY,

    // Interpolation
    FLAT,
    SMOOTH,
    NOPERSPECTIVE,
    CENTROID,

    // Boolean literals
    TRUE,
    FALSE,

    // Precision
    HIGH_PRECISION,
    MEDIUM_PRECISION,
    LOW_PRECISION,

    // Preprocessor-related
    VERSION,
    EXTENSION,
    REQUIRE,
    ENABLE,
    WARN,
    DISABLE,
    MAIN
};


// ============================================================
// Built-in GLSL types
// ============================================================

enum class KeyType {
    // --------------------------------------------------------
    // Scalar types
    // --------------------------------------------------------

    VOID,
    BOOL,
    INT,
    UINT,
    FLOAT,
    DOUBLE,

    // --------------------------------------------------------
    // Boolean vectors
    // --------------------------------------------------------

    BVEC2,
    BVEC3,
    BVEC4,

    // --------------------------------------------------------
    // Signed integer vectors
    // --------------------------------------------------------

    IVEC2,
    IVEC3,
    IVEC4,

    // --------------------------------------------------------
    // Unsigned integer vectors
    // --------------------------------------------------------

    UVEC2,
    UVEC3,
    UVEC4,

    // --------------------------------------------------------
    // Floating-point vectors
    // --------------------------------------------------------

    VEC2,
    VEC3,
    VEC4,

    // --------------------------------------------------------
    // Double-precision vectors
    // --------------------------------------------------------

    DVEC2,
    DVEC3,
    DVEC4,

    // --------------------------------------------------------
    // Floating-point matrices
    // --------------------------------------------------------

    MAT2,
    MAT3,
    MAT4,

    MAT2X2,
    MAT2X3,
    MAT2X4,

    MAT3X2,
    MAT3X3,
    MAT3X4,

    MAT4X2,
    MAT4X3,
    MAT4X4,

    // --------------------------------------------------------
    // Double-precision matrices
    // --------------------------------------------------------

    DMAT2,
    DMAT3,
    DMAT4,

    DMAT2X2,
    DMAT2X3,
    DMAT2X4,

    DMAT3X2,
    DMAT3X3,
    DMAT3X4,

    DMAT4X2,
    DMAT4X3,
    DMAT4X4,

    // --------------------------------------------------------
    // Atomic
    // --------------------------------------------------------

    ATOMIC_UINT,

    // --------------------------------------------------------
    // Samplers
    // --------------------------------------------------------

    SAMPLER1D,
    SAMPLER2D,
    SAMPLER3D,
    SAMPLERCUBE,

    SAMPLER1DSHADOW,
    SAMPLER2DSHADOW,
    SAMPLERCUBESHADOW,

    // Integer samplers
    ISAMPLER1D,
    ISAMPLER2D,
    ISAMPLER3D,
    ISAMPLERCUBE,

    // Unsigned integer samplers
    USAMPLER1D,
    USAMPLER2D,
    USAMPLER3D,
    USAMPLERCUBE,

    // --------------------------------------------------------
    // Array samplers
    // --------------------------------------------------------

    SAMPLER1DARRAY,
    SAMPLER2DARRAY,

    SAMPLER1DARRAYSHADOW,
    SAMPLER2DARRAYSHADOW,

    ISAMPLER1DARRAY,
    ISAMPLER2DARRAY,

    USAMPLER1DARRAY,
    USAMPLER2DARRAY,

    // --------------------------------------------------------
    // Images
    // --------------------------------------------------------

    IMAGE1D,
    IMAGE2D,
    IMAGE3D,
    IMAGECUBE,

    IIMAGE1D,
    IIMAGE2D,
    IIMAGE3D,
    IIMAGECUBE,

    UIMAGE1D,
    UIMAGE2D,
    UIMAGE3D,
    UIMAGECUBE,

    // --------------------------------------------------------
    // Image arrays
    // --------------------------------------------------------

    IMAGE1DARRAY,
    IMAGE2DARRAY,

    IIMAGE1DARRAY,
    IIMAGE2DARRAY,

    UIMAGE1DARRAY,
    UIMAGE2DARRAY,
};


// ============================================================
// Single-character syntax
// ============================================================

enum class KeyChar {
    // Parentheses
    L_PARENTHESIS,     // (
    R_PARENTHESIS,     // )

    // Square brackets
    L_SQUARE_BRACKET,  // [
    R_SQUARE_BRACKET,  // ]

    // Curly braces
    L_CURLY_BRACE,     // {
    R_CURLY_BRACE,     // }

    // Angle brackets
    L_ANGLE_BRACKET,   // <
    R_ANGLE_BRACKET,   // >

    // Punctuation
    COMMA,             // ,
    DOT,               // .
    COLON,             // :
    SEMICOLON,         // ;

    // Arithmetic
    PLUS,              // +
    MINUS,             // -
    STAR,              // *
    SLASH,             // /

    // Assignment / logical
    EQUAL,             // =
    EXCLAMATION,       // !
    QUESTION_MARK,     // ?

    // Bitwise
    AMPERSAND,         // &
    PIPE,              // |
    CARET,             // ^
    TILDE,             // ~

    // Other
    PERCENT,            // %
    HASH,               // #
};


// ============================================================
// KeyWord map
// ============================================================

inline const std::unordered_map<std::string_view, KeyWord> keywordMap = {
    // default operators
    {"dot",          KeyWord::DOT}, // todo: grammar, typed arguments
    {"length",        KeyWord::LENGTH},
    {"min",        KeyWord::MIN},
    {"max",        KeyWord::MAX},
    {"rank",        KeyWord::RANK},
    {"cross",        KeyWord::CROSS},
    {"cos",        KeyWord::COS},
    {"acos",        KeyWord::ACOS},
    {"sqrt",        KeyWord::SQRT},
    {"floor",        KeyWord::FLOOR},
    {"ldexp",        KeyWord::LDEXP},

    // Control flow
    {"if",          KeyWord::IF},
    {"else",        KeyWord::ELSE},
    {"for",         KeyWord::FOR},
    {"while",       KeyWord::WHILE},
    {"do",           KeyWord::DO},
    {"switch",      KeyWord::SWITCH},
    {"case",        KeyWord::CASE},
    {"default",     KeyWord::DEFAULT},
    {"break",       KeyWord::BREAK},
    {"continue",    KeyWord::CONTINUE},
    {"return",      KeyWord::RETURN},
    {"discard",     KeyWord::DISCARD},

    // Declarations / qualifiers
    {"const",       KeyWord::CONST},
    {"in",          KeyWord::IN},
    {"out",         KeyWord::OUT},
    {"inout",       KeyWord::INOUT},
    {"uniform",     KeyWord::UNIFORM},
    {"buffer",      KeyWord::BUFFER},
    {"shared",      KeyWord::SHARED},

    // Structs
    {"struct",      KeyWord::STRUCT},

    // Layout
    {"layout",      KeyWord::LAYOUT},

    // Memory qualifiers
    {"coherent",    KeyWord::COHERENT},
    {"volatile",    KeyWord::VOLATILE},
    {"restrict",    KeyWord::RESTRICT},
    {"readonly",    KeyWord::READONLY},
    {"writeonly",   KeyWord::WRITEONLY},

    // Interpolation
    {"flat",        KeyWord::FLAT},
    {"smooth",      KeyWord::SMOOTH},
    {"noperspective", KeyWord::NOPERSPECTIVE},
    {"centroid",    KeyWord::CENTROID},

    // Boolean literals
    {"true",        KeyWord::TRUE},
    {"false",       KeyWord::FALSE},

    // Precision
    {"highp",       KeyWord::HIGH_PRECISION},
    {"mediump",     KeyWord::MEDIUM_PRECISION},
    {"lowp",        KeyWord::LOW_PRECISION},
    {"main",        KeyWord::MAIN},
};


// ============================================================
// Key type map
// ============================================================

inline const std::unordered_map<std::string_view, KeyType> keytypeMap = {
    // Scalar types
    {"void",        KeyType::VOID},
    {"bool",        KeyType::BOOL},
    {"int",         KeyType::INT},
    {"uint",        KeyType::UINT},
    {"float",       KeyType::FLOAT},
    {"double",      KeyType::DOUBLE},

    // Boolean vectors
    {"bvec2",       KeyType::BVEC2},
    {"bvec3",       KeyType::BVEC3},
    {"bvec4",       KeyType::BVEC4},

    // Signed integer vectors
    {"ivec2",       KeyType::IVEC2},
    {"ivec3",       KeyType::IVEC3},
    {"ivec4",       KeyType::IVEC4},

    // Unsigned integer vectors
    {"uvec2",       KeyType::UVEC2},
    {"uvec3",       KeyType::UVEC3},
    {"uvec4",       KeyType::UVEC4},

    // Floating-point vectors
    {"vec2",        KeyType::VEC2},
    {"vec3",        KeyType::VEC3},
    {"vec4",        KeyType::VEC4},

    // Double-precision vectors
    {"dvec2",       KeyType::DVEC2},
    {"dvec3",       KeyType::DVEC3},
    {"dvec4",       KeyType::DVEC4},

    // Matrices
    {"mat2",        KeyType::MAT2},
    {"mat3",        KeyType::MAT3},
    {"mat4",        KeyType::MAT4},

    {"mat2x2",      KeyType::MAT2X2},
    {"mat2x3",      KeyType::MAT2X3},
    {"mat2x4",      KeyType::MAT2X4},

    {"mat3x2",      KeyType::MAT3X2},
    {"mat3x3",      KeyType::MAT3X3},
    {"mat3x4",      KeyType::MAT3X4},

    {"mat4x2",      KeyType::MAT4X2},
    {"mat4x3",      KeyType::MAT4X3},
    {"mat4x4",      KeyType::MAT4X4},

    // Double-precision matrices
    {"dmat2",       KeyType::DMAT2},
    {"dmat3",       KeyType::DMAT3},
    {"dmat4",       KeyType::DMAT4},

    {"dmat2x2",     KeyType::DMAT2X2},
    {"dmat2x3",     KeyType::DMAT2X3},
    {"dmat2x4",     KeyType::DMAT2X4},

    {"dmat3x2",     KeyType::DMAT3X2},
    {"dmat3x3",     KeyType::DMAT3X3},
    {"dmat3x4",     KeyType::DMAT3X4},

    {"dmat4x2",     KeyType::DMAT4X2},
    {"dmat4x3",     KeyType::DMAT4X3},
    {"dmat4x4",     KeyType::DMAT4X4},

    // Atomic
    {"atomic_uint", KeyType::ATOMIC_UINT},

    // Samplers
    {"sampler1D",   KeyType::SAMPLER1D},
    {"sampler2D",   KeyType::SAMPLER2D},
    {"sampler3D",   KeyType::SAMPLER3D},
    {"samplerCube", KeyType::SAMPLERCUBE},

    {"sampler1DShadow",   KeyType::SAMPLER1DSHADOW},
    {"sampler2DShadow",   KeyType::SAMPLER2DSHADOW},
    {"samplerCubeShadow", KeyType::SAMPLERCUBESHADOW},

    // Integer samplers
    {"isampler1D",  KeyType::ISAMPLER1D},
    {"isampler2D",  KeyType::ISAMPLER2D},
    {"isampler3D",  KeyType::ISAMPLER3D},
    {"isamplerCube", KeyType::ISAMPLERCUBE},

    // Unsigned integer samplers
    {"usampler1D",  KeyType::USAMPLER1D},
    {"usampler2D",  KeyType::USAMPLER2D},
    {"usampler3D",  KeyType::USAMPLER3D},
    {"usamplerCube", KeyType::USAMPLERCUBE},

    // Array samplers
    {"sampler1DArray", KeyType::SAMPLER1DARRAY},
    {"sampler2DArray", KeyType::SAMPLER2DARRAY},

    {"sampler1DArrayShadow", KeyType::SAMPLER1DARRAYSHADOW},
    {"sampler2DArrayShadow", KeyType::SAMPLER2DARRAYSHADOW},

    {"isampler1DArray", KeyType::ISAMPLER1DARRAY},
    {"isampler2DArray", KeyType::ISAMPLER2DARRAY},

    {"usampler1DArray", KeyType::USAMPLER1DARRAY},
    {"usampler2DArray", KeyType::USAMPLER2DARRAY},

    // Images
    {"image1D", KeyType::IMAGE1D},
    {"image2D", KeyType::IMAGE2D},
    {"image3D", KeyType::IMAGE3D},
    {"imageCube", KeyType::IMAGECUBE},

    {"iimage1D", KeyType::IIMAGE1D},
    {"iimage2D", KeyType::IIMAGE2D},
    {"iimage3D", KeyType::IIMAGE3D},
    {"iimageCube", KeyType::IIMAGECUBE},

    {"uimage1D", KeyType::UIMAGE1D},
    {"uimage2D", KeyType::UIMAGE2D},
    {"uimage3D", KeyType::UIMAGE3D},
    {"uimageCube", KeyType::UIMAGECUBE},

    // Image arrays
    {"image1DArray", KeyType::IMAGE1DARRAY},
    {"image2DArray", KeyType::IMAGE2DARRAY},

    {"iimage1DArray", KeyType::IIMAGE1DARRAY},
    {"iimage2DArray", KeyType::IIMAGE2DARRAY},

    {"uimage1DArray", KeyType::UIMAGE1DARRAY},
    {"uimage2DArray", KeyType::UIMAGE2DARRAY},
};


// ============================================================
// Key character map
// ============================================================

inline const std::unordered_map<char, KeyChar> keycharMap = {
    // Parentheses
    {'(', KeyChar::L_PARENTHESIS},
    {')', KeyChar::R_PARENTHESIS},

    // Square brackets
    {'[', KeyChar::L_SQUARE_BRACKET},
    {']', KeyChar::R_SQUARE_BRACKET},

    // Curly braces
    {'{', KeyChar::L_CURLY_BRACE},
    {'}', KeyChar::R_CURLY_BRACE},

    // Angle brackets
    {'<', KeyChar::L_ANGLE_BRACKET},
    {'>', KeyChar::R_ANGLE_BRACKET},

    // Punctuation
    {',', KeyChar::COMMA},
    {'.', KeyChar::DOT},
    {':', KeyChar::COLON},
    {';', KeyChar::SEMICOLON},

    // Arithmetic
    {'+', KeyChar::PLUS},
    {'-', KeyChar::MINUS},
    {'*', KeyChar::STAR},
    {'/', KeyChar::SLASH},

    // Assignment / logical
    {'=', KeyChar::EQUAL},
    {'!', KeyChar::EXCLAMATION},
    {'?', KeyChar::QUESTION_MARK},

    // Bitwise
    {'&', KeyChar::AMPERSAND},
    {'|', KeyChar::PIPE},
    {'^', KeyChar::CARET},
    {'~', KeyChar::TILDE},

    // Other
    {'%', KeyChar::PERCENT},
    {'#', KeyChar::HASH},
};
