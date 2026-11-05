#include "code_dependency.h"

#include "code_dependency.h"

#include <string>


std::string StructDependency::GlslCode() const
{
    std::string code;

    // note: todo: bug: seems to happen in connection with the array reference psd functions from shared math
    if(type == "hash"){
        return "";
    }

    code += "struct " + type + "\n";
    code += "{\n";

    for(const auto& field : fields)
    {
        code += "    ";
        code += field.varType;
        code += " ";
        code += field.varName;
        code += ";\n";
    }

    code += "};\n\n";

    return code;
}

#include <regex>
#include <stdexcept>

std::string FunctionDependency::GlslCode() const
{
    std::string code;

    code += returnType.varType;
    code += " ";
    code += name;
    code += "(";

    static const std::regex arrayRegex(
        R"(^\s*(const\s+)?std::array\s*<\s*(.+)\s*,\s*(\d+)\s*>\s*(&)?\s*$)"
    );

    for (std::size_t i = 0; i < arguments.size(); ++i)
    {
        if (i > 0)
            code += ", ";

        const auto& arg = arguments[i];

        std::smatch match;

        if (std::regex_match(arg.varType, match, arrayRegex))
        {
            const bool isConst = match[1].matched;
            const std::string elementType = match[2].str();
            const std::string arraySize = match[3].str();
            const bool isReference = match[4].matched;

            if (isConst || !isReference)
            {
                throw std::runtime_error(
                    "GLSL array arguments must be non-const references: " +
                    arg.varType + " please see shared definition in SharedMath::" + this->GetName()
                );
            }

            // Translate std::array<T, N>& into GLSL inout T name[N].
            code += "inout ";
            code += elementType;
            code += " ";
            code += arg.varName;
            code += "[";
            code += arraySize;
            code += "]";
        }
        else
        {
            // Preserve existing behaviour for all other types.
            code += arg.varType;
            code += " ";
            code += arg.varName;
        }
    }

    code += ")\n";
    code += body;
    code += "\n\n";

    return code;
}





Variable::Variable(const std::string& varType, const std::string& varName){
    this->varType = varType;
    this->varName = varName;

}

Variable::Variable(){
    varName = "";
    varType = "";
}


bool Variable::IsEmpty(){
    return varType.empty() && varName.empty();
}

StructDependency::StructDependency(const std::string& typeName){
    this->type = typeName;
}
    
const std::string& StructDependency::GetTypeName() const {
    return type; 
}

const std::vector<Variable>& StructDependency::GetFields() const { 
    return fields; 
}

void StructDependency::AddField(const std::string& type, const std::string& name){
    fields.push_back(Variable(type, name));
}

FunctionDependency::FunctionDependency(){
}

const std::string& FunctionDependency::GetFunctionName() const { 
    return name;
}

const std::string& FunctionDependency::GetQulifiedName() const{
    return qualifiedName;
}

const Variable& FunctionDependency::GetReturnType() const{
    return returnType;
}

const std::vector<Variable>& FunctionDependency::GetArguments() const{
    return arguments;
}

const std::string& FunctionDependency::GetBody() const{
    return body;
}

const std::string& FunctionDependency::GetName() const{
    return name;
}


int FunctionDependency::GetNumParams() const{
    return arguments.size();
}

void FunctionDependency::SetBody(const std::string& body){
    this->body = body;
}

void FunctionDependency::SetReturnType(const std::string& returnType){
    this->returnType = Variable(returnType, "");
}

void FunctionDependency::AddArgument(const std::string& argType, const std::string& argName){
    arguments.push_back(Variable(argType, argName));
}

void FunctionDependency::SetName(const std::string& name){
    this->name = name;
}

void FunctionDependency::SetQualifiedName(const std::string& qualifiedName){
    this->qualifiedName = qualifiedName;
}