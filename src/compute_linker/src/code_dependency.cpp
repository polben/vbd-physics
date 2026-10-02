#include "code_dependency.h"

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