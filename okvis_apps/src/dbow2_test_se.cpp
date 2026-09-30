/**
 * @file dbow2_test.cpp
 * @brief Testing/generating DBoW2 vocabulary.
 *
 * License: BSD, see https://github.com/dorian3d/DBoW2/blob/master/LICENSE.txt
 * @author Dorian Galvez-Lopez
 * @author Stefan Leutenegger
 *
 */

#include <iostream>
#include <vector>

// DBoW2
#include <DBoW2/DBoW2.h> // defines Surf64Vocabulary and Surf64Database
#include <DBoW2/FSuperEvent.hpp>

#include <boost/filesystem.hpp>

// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <superevent/superevent_util_inl.hpp>

// BRISK
//#include <brisk/brisk.h>

using namespace DBoW2;
//using namespace DUtils;
using namespace std;
using DescriptorDataType_ = superevent::SuperEvent::DescriptorDataType_;

/// \brief BRISK vocabulary.
typedef DBoW2::TemplatedVocabulary<DBoW2::FSuperEvent::TDescriptor, DBoW2::FSuperEvent>
  FSuperEventVocabulary;

/// \brief BRISK database.
typedef DBoW2::TemplatedDatabase<DBoW2::FSuperEvent::TDescriptor, DBoW2::FSuperEvent>
  FSuperEventDatabase;
// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

/// \brief Load features from path.
/// \param path Path.
/// @param[out] features The loaded features.
void loadFeatures(const string &path, vector<vector<vector<DescriptorDataType_> > > &features);

/// \brief Test vocabulary creation.
/// \param features Features.
void testVocCreation(const vector<vector<vector<DescriptorDataType_> > > &features);

/// \brief Test database.
/// \param features Features.
void testDatabase(const vector<vector<vector<DescriptorDataType_> > > &features);

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

const int NIMAGES = 4; ///< number of training images
const double SCALE_FACTOR = superevent::SuperEvent::kDescriptorQuantizationScalingFactor_;
const double CUTOFF_VAL = superevent::SuperEvent::kMaxDescriptorValueRange_;
std::string voc_path;
std::string db_path;

// - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -


// ----------------------------------------------------------------------------

/// \brief Main
/// \param argc argc.
/// \param argv argv.
int main(int argc, char **argv)
{

  if (argc != 2) {
    std::cout << "Usage: ./" << argv[0] << " dataset-folder\n";
    return -1;
  }

  std::string path(argv[1]);

  vector<vector<vector<DescriptorDataType_> > > features;

  // Choose name depending on descriptor data type defined in SuperEvent
  if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, float>::value) {
    voc_path = "se_fp32_small_voc.yml.gz";
    db_path = "se_fp32_small_db.yml.gz";
  } else if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, int8_t>::value) {
    voc_path = "se_int8_small_voc.yml.gz";
    db_path = "se_int8_small_db.yml.gz";
  } else {
    throw std::runtime_error(
        "Please defnine name for dbow type SuperEvent::DescriptorDataType_ (set in superevent.hpp).");
  }

  loadFeatures(path, features);

  testVocCreation(features);

  testDatabase(features);

  return 0;
}

// ----------------------------------------------------------------------------

void loadFeatures(const string &path, vector<vector<vector<DescriptorDataType_> > > &features)
{
  features.clear();
  features.reserve(NIMAGES);

  for (int i=0; i<NIMAGES; ++i) {
    features.push_back(vector<vector<DescriptorDataType_>>{});
    std::string file_path{path + "/" + std::to_string(i) + ".txt"};
    std::ifstream infile(file_path);
    if(!infile.is_open())
    {
      throw std::runtime_error(file_path + " does not exist.");
    }
    int number_of_lines = 0;
    std::string line;
    while (std::getline(infile, line)) {
      ++number_of_lines;
    }
    infile.clear();
    infile.seekg(0, std::ios::beg);
    std::cout << "Processing file " << i << " with " << number_of_lines << " lines.\n";

    for (int j=0; j<500; ++j) {
      features[i].push_back(vector<DescriptorDataType_>());
      if(!std::getline(infile, line)) throw std::runtime_error("Problem reading line.");
      std::stringstream stream(line);
      std::string s;

      for (int k=0; k<superevent::SuperEvent::kDescriptorLen_; ++k) {
        if(!std::getline(stream, s, ' ')) throw std::runtime_error("Problem reading value.");
        double doubleValue = std::stod(s);
        if constexpr (std::is_same<superevent::SuperEvent::DescriptorDataType_, int8_t>::value) {
          doubleValue = round(doubleValue * SCALE_FACTOR);
          doubleValue = std::clamp(doubleValue, -CUTOFF_VAL, CUTOFF_VAL);
        }
        features[i][j].emplace_back() = static_cast<DescriptorDataType_>(doubleValue);
      }
      if(features[i][j].size() != FSuperEvent::L) throw std::runtime_error("Not enough values read");
    }

    // Discard rest
    std::getline(infile, line);
  }
}

// ----------------------------------------------------------------------------

void testVocCreation(const vector<vector<vector<DescriptorDataType_> > > &features)
{
  // branching factor and depth levels
  const int k = 9;
  const int L = 3;
  const WeightingType weight = TF_IDF;
  const ScoringType score = L1_NORM;

  FSuperEventVocabulary voc(k, L, weight, score);

  cout << "Creating a small " << k << "^" << L << " vocabulary..." << endl;
  voc.create(features);
  cout << "... done!" << endl;

  cout << "Vocabulary information: " << endl
  << voc << endl << endl;

  // lets do something with this vocabulary
  cout << "Matching images against themselves (0 low, 1 high): " << endl;
  BowVector v1, v2;
  for(size_t i = 0; i < NIMAGES; i++)
  {
    voc.transform(features[i], v1);
    for(size_t j = 0; j < NIMAGES; j++)
    {
      voc.transform(features[j], v2);

      double score = voc.score(v1, v2);
      cout << "Image " << i << " vs Image " << j << ": " << score << endl;
    }
  }

  // save the vocabulary to disk
  cout << endl << "Saving vocabulary..." << endl;
  voc.save(voc_path);
  cout << "Done" << endl;
}

// ----------------------------------------------------------------------------

void testDatabase(const vector<vector<vector<DescriptorDataType_> > > &features)
{
  cout << "Creating a small database..." << endl;

  // load the vocabulary from disk
  FSuperEventVocabulary voc(voc_path);

  FSuperEventDatabase db(voc, false, 0); // false = do not use direct index
  // (so ignore the last param)
  // The direct index is useful if we want to retrieve the features that
  // belong to some vocabulary node.
  // db creates a copy of the vocabulary, we may get rid of "voc" now

  // add images to the database
  for(size_t i = 0; i < NIMAGES; i++)
  {
    db.add(features[i]);
  }

  cout << "... done!" << endl;

  cout << "Database information: " << endl << db << endl;

  // and query the database
  cout << "Querying the database: " << endl;

  QueryResults ret;
  for(size_t i = 0; i < NIMAGES; i++)
  {
    db.query(features[i], ret, 4);

    // ret[0] is always the same image in this case, because we added it to the
    // database. ret[1] is the second best match.

    cout << "Searching for Image " << i << ". " << ret << endl;
  }

  cout << endl;

  // we can save the database. The created file includes the vocabulary
  // and the entries added
  cout << "Saving database..." << endl;
  db.save(db_path);
  cout << "... done!" << endl;

  // once saved, we can load it again
  cout << "Retrieving database once again..." << endl;
  FSuperEventDatabase db2(db_path);
  cout << "... done! This is: " << endl << db2 << endl;

  cout << "Querying the database again: " << endl;

  QueryResults ret2;
  for(size_t i = 0; i < NIMAGES; i++)
  {
    db2.query(features[i], ret2, 4);

    // ret[0] is always the same image in this case, because we added it to the
    // database. ret[1] is the second best match.

    cout << "Searching for Image " << i << ". " << ret2 << endl;
  }

  cout << endl;
}

// ----------------------------------------------------------------------------


