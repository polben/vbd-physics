#include "file_reader.h"
#include <gtest/gtest.h>
#include "source_file.h"

class FileReaderTest : public ::testing::Test{

protected:
void SetUp() override{

}

void TearDown() override{
    
}
};

TEST_F(FileReaderTest, CanReadTextFile){
    std::string testRead;
    FileReader::readTextFile("test_file_reader.cpp", testRead);

    ASSERT_GT(testRead.size(), 0);

    std::string fixedTestName1 = "CanRead";
    std::string fixedTestName2 = "TextFile";
    std::string searchName = fixedTestName1 + fixedTestName2;

    auto testNameLocation = testRead.find(searchName);
    
    ASSERT_NE(testNameLocation, std::string::npos);

}

TEST_F(FileReaderTest, TestReadSources){

    std::filesystem::path folderPath = 
        FileReader::ProjectRootDirectory() / "src" / "io" / "file_reader";

    const auto srcs = FileReader::GetSourceFiles(folderPath, SourceReadMode::ALL);

    const std::string& TARGET_FILE_CPP = "test_file_reader.cpp";
    const std::string& TARGET_FILE_HPP = "file_reader.h";

    bool findsCpp = false;
    bool findsAnalyzer = false;

    for(const auto& sourceFile : srcs){
        if(sourceFile.GetFilename() == TARGET_FILE_CPP){
            findsCpp = true;
            ASSERT_TRUE(sourceFile.GetFileContent().size() > 0) << "failing filename=" << sourceFile.GetFilename();

            ASSERT_TRUE(sourceFile.GetFileContent().find("TestCanReadFolder") != std::string::npos);

            continue;
        }

        if(sourceFile.GetFilename() == TARGET_FILE_HPP){
            findsAnalyzer = true;
            ASSERT_TRUE(sourceFile.GetFileContent().size() > 0) << "failing filename=" << sourceFile.GetFilename();
            
            continue;
        }

    }

    ASSERT_TRUE(findsCpp);
    ASSERT_TRUE(findsAnalyzer);
}